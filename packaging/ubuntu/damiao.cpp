// Ubuntu distribution: fixed six-axis, position-only system for the DaMiao serial adapter.
// No reset, persistent zero, mode change or fault clearing commands.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>
#include <fcntl.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>
#include <nlohmann/json.hpp>
#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace dmmotor_hardware_interface {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Callback = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
using Data = std::array<uint8_t, 8>;

class DMMototHardwareInterface final : public hardware_interface::SystemInterface {
  struct Axis {
    int id{}, dir{};
    double zero{}, kp{}, kd{}, vmax{}, travel{};
    double position{}, velocity{}, command{}, previous{};
    Clock::time_point last{};
  };
  std::array<Axis, 6> axes_{};
  std::vector<uint8_t> rx_;
  int fd_{-1};
  bool armed_{false};
  std::string port_;
  const rclcpp::Logger log_ = rclcpp::get_logger("mockway.damiao");

  bool send(int id, const Data &data) {
    uint8_t packet[30] = {0x55,0xaa,30,3,1,0,0,0,10,0,0,0,0,
      uint8_t(id),uint8_t(id >> 8),0,0,0,8,0,0};
    std::copy(data.begin(), data.end(), packet + 21);
    return ::write(fd_, packet, sizeof(packet)) == sizeof(packet);
  }
  static Data mode(uint8_t code) {
    return {255,255,255,255,255,255,255,code};
  }
  static Data position(const Axis &a) {
    const double raw = a.zero + a.dir * a.command;
    const unsigned p = std::lround((raw + 12.5) * 65535 / 25);
    const unsigned kp = std::lround(a.kp * 4095 / 500);
    const unsigned kd = std::lround(a.kd * 4095 / 5);
    // Zero velocity and zero feed-forward torque (midpoint of 12-bit fields).
    return {uint8_t(p >> 8), uint8_t(p), 0x7f, uint8_t(0xf0 | (kp >> 8)),
            uint8_t(kp), uint8_t(kd >> 4), uint8_t((kd << 4) | 7), 0xff};
  }
  void stop() {
    if (fd_ < 0) return;
    if (armed_) {
      for (auto &a : axes_)
        if (!send(a.id, mode(0xfd))) RCLCPP_ERROR(log_, "Disable TX failed: %d", a.id);
    }
    armed_ = false;
    ::close(fd_);
    fd_ = -1;
  }
  bool receive(int required_state) {
    uint8_t buffer[512];
    auto count = ::read(fd_, buffer, sizeof(buffer));
    if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return false;
    if (count > 0) rx_.insert(rx_.end(), buffer, buffer + count);
    while (rx_.size() >= 16) {
      if (rx_[0] != 0xaa || rx_[1] != 0x11 || rx_[15] != 0x55) {
        rx_.erase(rx_.begin());
        continue;
      }
      // Master ID 0, slave 1..6. Reject unexpected bus traffic.
      const auto *d = rx_.data() + 7;
      int id = d[0] & 15;
      if (rx_[3] || rx_[4] || rx_[5] || rx_[6] || id < 1 || id > 6 ||
          (d[0] >> 4) != required_state) return false;
      auto &a = axes_[id-1];
      auto q = a.dir * (((d[1] << 8) | d[2]) * 25.0 / 65535 - 12.5 - a.zero);
      auto v = a.dir * (((d[3] << 4) | (d[4] >> 4)) * 2.0 / 4095 - 1) * a.vmax;
      if (std::abs(q) > a.travel || std::abs(v) > 1.0 ||
          (required_state && std::abs(q - a.previous) > 0.12)) return false;
      a.position = q;
      a.velocity = v;
      a.last = Clock::now();
      rx_.erase(rx_.begin(), rx_.begin()+16);
    }
    return true;
  }
  bool handshake(bool enable) {
    rx_.clear();
    if (tcflush(fd_, TCIFLUSH)) return false;
    auto begin = Clock::now();
    for (auto &a : axes_) {
      const Data query{uint8_t(a.id),0,0xcc,0,0,0,0,0};
      if (!send(enable ? a.id : 0x7ff, enable ? mode(0xfc) : query)) return false;
    }
    while (Clock::now() - begin < 80ms) {
      if (!receive(enable ? 1 : 0)) return false;
      if (std::all_of(axes_.begin(), axes_.end(), [begin](const Axis &a){return a.last >= begin;})) {
        for (auto &a : axes_) {
          if (std::abs(a.position) > 0.05 || std::abs(a.velocity) > 0.05) return false;
          a.previous = a.command = a.position;
        }
        return true;
      }
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }
  Result fail() {
    RCLCPP_ERROR(log_, "Drive state, feedback timeout, tracking, limit or I/O fault. Requesting disable.");
    stop();
    return Result::ERROR;
  }

public:
  ~DMMototHardwareInterface() override { stop(); }
  Callback on_init(const hardware_interface::HardwareInfo &info) override {
    const auto *permit = std::getenv("MOCKWAY_ARMED");
    const auto *path = std::getenv("MOCKWAY_CALIBRATION");
    const auto *domain = std::getenv("ROS_DOMAIN_ID");
    if (!permit || std::string(permit) != "ENABLE-6" || !path || !domain ||
        std::string(domain) != "65" || info.joints.size() != 6 ||
        SystemInterface::on_init(info) != Callback::SUCCESS) return Callback::ERROR;
    try {
      std::ifstream stream(path);
      auto cfg = nlohmann::json::parse(stream);
      if (cfg.at("verified") != true || cfg.at("axes").size() != 6) return Callback::ERROR;
      port_ = cfg.at("port").get<std::string>();
      if (port_.rfind("/dev/",0) != 0) return Callback::ERROR;
      for (int i=0; i<6; ++i) {
        auto &a = axes_[i];
        const auto &j = cfg.at("axes").at(i);
        a.id = i+1;
        const bool large = i==1 || i==2;
        if (info.joints[i].name != "joint" + std::to_string(a.id) ||
            j.at("id") != a.id || j.at("master") != 0 ||
            j.at("model") != (large ? "DM4340" : "DM_J4310_2EC") ||
            (j.at("dir") != 1 && j.at("dir") != -1)) return Callback::ERROR;
        a.vmax = large ? 8 : 30;
        a.dir = j.at("dir").get<int>();
        a.zero = j.at("zero").get<double>();
        a.travel = j.at("travel").get<double>();
        a.kp = j.at("kp").get<double>();
        a.kd = j.at("kd").get<double>();
        if (!(a.travel > 0 && a.travel <= (i==0 || i==2 ? 3.14 : 6.28) &&
              std::abs(a.zero)+a.travel < 12.5 && a.kp >= 0.13 && a.kp <= 500 &&
              a.kd >= 0.002 && a.kd <= 5)) return Callback::ERROR;
      }
    } catch (const std::exception &e) {
      RCLCPP_ERROR(log_, "Calibration: %s", e.what());
      return Callback::ERROR;
    }
    return Callback::SUCCESS;
  }
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> out;
    for (auto &a : axes_) {
      const auto &name = info_.joints[a.id-1].name;
      out.emplace_back(name, "position", &a.position);
      out.emplace_back(name, "velocity", &a.velocity);
    }
    return out;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> out;
    for (auto &a : axes_) out.emplace_back(info_.joints[a.id-1].name, "position", &a.command);
    return out;
  }
  Callback on_configure(const rclcpp_lifecycle::State &) override {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    termios tio{};
    if (fd_ < 0 || flock(fd_, LOCK_EX | LOCK_NB) || tcgetattr(fd_, &tio)) {
      stop(); return Callback::ERROR;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CSTOPB | CRTSCTS);
    if (cfsetspeed(&tio, B921600) || tcsetattr(fd_, TCSANOW, &tio) || !handshake(false)) {
      stop(); return Callback::ERROR;
    }
    return Callback::SUCCESS;
  }
  Callback on_activate(const rclcpp_lifecycle::State &) override {
    if (fd_ < 0 || !handshake(false)) { stop(); return Callback::ERROR; }
    armed_ = true;
    if (!handshake(true)) { stop(); return Callback::ERROR; }
    return Callback::SUCCESS;
  }
  Callback on_deactivate(const rclcpp_lifecycle::State &) override { stop(); return Callback::SUCCESS; }
  Callback on_shutdown(const rclcpp_lifecycle::State &) override { stop(); return Callback::SUCCESS; }
  Callback on_cleanup(const rclcpp_lifecycle::State &) override { stop(); return Callback::SUCCESS; }
  Callback on_error(const rclcpp_lifecycle::State &) override { stop(); return Callback::SUCCESS; }
  Result read(const rclcpp::Time &, const rclcpp::Duration &) override {
    if (!armed_) return Result::OK;
    for (auto &a : axes_) if (Clock::now()-a.last > 100ms) return fail();
    if (!receive(1)) return fail();
    return Result::OK;
  }
  Result write(const rclcpp::Time &, const rclcpp::Duration &) override {
    if (!armed_) return Result::OK;
    for (auto &a : axes_) {
      if (!std::isfinite(a.command) || std::abs(a.command) > a.travel ||
          std::abs(a.command - a.previous) > 0.025 || std::abs(a.command - a.position) > 0.12 ||
          Clock::now()-a.last > 100ms) return fail();
    }
    for (auto &a : axes_) {
      if (!send(a.id, position(a))) return fail();
      a.previous = a.command;
    }
    return Result::OK;
  }
};
}  // namespace dmmotor_hardware_interface

PLUGINLIB_EXPORT_CLASS(dmmotor_hardware_interface::DMMototHardwareInterface, hardware_interface::SystemInterface)
