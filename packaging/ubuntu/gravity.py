#!/usr/bin/env python3
"""Standalone ROS 2 commissioning node. Never accept direct torque targets via HTTP."""
import argparse
import json
import math
import secrets
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import pinocchio as pin
import rclpy
import serial
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import JointState

import commission as dm

IDS = range(1, 7)
NAMES = [f"joint{i}" for i in IDS]
CONFIG = Path.home() / ".config/mockway-ros2/arm.json"
NOW = time.monotonic


def number(v, low, high):
    if type(v) not in (int, float) or not math.isfinite(v) or not low <= v <= high:
        raise ValueError(f"参数须在 {low} 至 {high} 范围内")
    return v


def validate(cfg, port):
    dm.verify(cfg)
    g = cfg["gravity"]
    if cfg["port"] != port or g["verified"] is not True:
        raise ValueError("串口不匹配或重力配置未确认")
    number(g["max_seconds"], 1, 3600)
    number(g["max_scale"], 0.01, 1)
    for a in cfg["axes"]:
        number(a["gravity_kd"], 0.002, 5)
        number(a["ff_limit"], 0.01, 28 if a["id"] in (2, 3) else 10)


def packet(i, data):
    b = bytearray(dm.request(i))
    b[13:15] = bytes([i, 0])
    b[21:29] = data
    return bytes(b)


def mode(code):
    return b"".join(packet(i, bytes([255] * 7 + [code])) for i in IDS)


def command(axis, raw, torque):
    # MIT position field follows measured raw angle, kp=0, velocity target near zero.
    i = axis["id"]
    tmax = 28 if i in (2, 3) else 10
    p = round((number(raw, -12.5, 12.5) + 12.5) * 65535 / 25)
    kd = round(axis["gravity_kd"] * 4095 / 5)
    t = round((number(torque, -tmax, tmax) / tmax + 1) * 4095 / 2)
    return packet(i, bytes([p >> 8, p & 255, 127, 240, 0, kd >> 4,
                            ((kd & 15) << 4) | (t >> 8), t & 255]))


def exchange(bus, frames, state, stopping=False):
    deadline = NOW() + 0.04
    if stopping:
        try:
            bus.reset_input_buffer()
        except OSError:
            pass
    if (not stopping and bus.in_waiting) or bus.write(frames) != len(frames):
        raise OSError("串口存在积压或发送失败")
    buf = bytearray()
    while len(buf) < 96 and NOW() < deadline:
        buf.extend(bus.read(96-len(buf)))
    if len(buf) != 96 or NOW() >= deadline:
        raise OSError("六轴回包超时")
    result = {}
    for j in range(0, 96, 16):
        frame = buf[j:j+16]
        s = dm.decode(frame)
        if (frame[:2] != b"\xaa\x11" or frame[-1] != 0x55 or s["master"] != 0
                or s["state"] != state or s["id"] not in IDS or s["id"] in result
                or abs(s["velocity"]) > (0.5 if state else 0.05)
                or max(s["mos"], s["motor"]) >= 60):
            raise ValueError("反馈异常：检查状态、ID、速度、温度与适配器")
        result[s["id"]] = s["raw"]
    return [result[i] for i in IDS]


class Control:
    def __init__(self, port=None, permit=False, config=CONFIG, publish=None):
        urdf = Path(get_package_share_directory("mockway_description")) / "urdf/mockway_description.urdf"
        self.model = pin.buildModelFromUrdf(str(urdf))
        if list(self.model.names)[1:] != NAMES or self.model.nq != 6 or self.model.nv != 6:
            raise ValueError("URDF 关节不匹配")
        self.data = self.model.createData()
        self.port, self.permit, self.config, self.publish = port, permit, config, publish
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.stop_epoch = 0
        self.worker = None
        self.owner = None
        self.deadline = 0
        self.preview = None
        self.sim_zero = None
        self.info = dict(port=port, permit=permit, calibrated=False, phase="待检查",
                         values=[], running=False, error="", seconds=0, hz=0, sent=None)

    def update(self, raw, axes, scale, limit, active=False):
        q = np.array([(r-a["zero"])*a["dir"] for r, a in zip(raw, axes)], dtype=float)
        for i, (a, v) in enumerate(zip(axes, q)):
            bound = min(3.14 if i in (0, 2) else 6.28, a["travel"] or 0)
            if active and (not np.isfinite(v) or abs(v) >= bound):
                raise ValueError(f"J{i+1} 超出行程")
        gravity = pin.computeGeneralizedGravity(self.model, self.data, q).copy()
        if not np.all(np.isfinite(gravity)):
            raise ValueError("动力学计算异常")
        values = []
        for r, a, v, g in zip(raw, axes, q, gravity):
            cap = min(limit, a.get("ff_limit") or limit)
            ff = float(np.clip(g * a["dir"] * scale, -cap, cap))
            values.append([r, a["zero"], float(v), float(g), ff])
        self.info["values"] = values
        if self.publish:
            self.publish(q.tolist(), gravity.tolist())
        return values

    def setup(self, body):
        scale = number(body["scale"], 0.01, 1)
        limit = number(body["limit"], 0.01, 28)
        duration = number(body["duration"], 1, 3600)
        if self.port:
            cfg = json.loads(self.config.read_text())
            if cfg["port"] != self.port or len(cfg["axes"]) != 6:
                raise ValueError("需使用标定时的串口和六轴配置")
            for i, a in enumerate(cfg["axes"], 1):
                if a["id"] != i or a["dir"] not in (1, -1) or a["model"] != dm.model(i):
                    raise ValueError("标定参数不匹配")
                number(a["zero"], -12.5, 12.5)
        else:
            if self.sim_zero is None:
                raise ValueError("请先记录模拟零点")
            cfg = dict(axes=[dict(zero=x, dir=-1 if i == 3 else 1, travel=3.14)
                             for i, x in enumerate(self.sim_zero, 1)])
        return cfg, scale, limit, duration

    def act(self, action, body):
        if action == "stop":
            self.stop_epoch += 1
            self.cancel.set()
            return
        if action == "beat":
            if self.owner and body.get("owner") == self.owner and NOW() < self.deadline:
                self.deadline = NOW() + 1.0
            return
        epoch = self.stop_epoch
        if not self.lock.acquire(blocking=False):
            raise ValueError("其他操作进行中")
        try:
            if self.worker and self.worker.is_alive():
                raise ValueError("请先停止补偿")
            self.info.update(error="", hz=0, seconds=0)
            old = self.preview
            self.preview = None
            if action == "scan":
                raw = dm.capture(self.port, 1) if self.port else [0.0]*6
                self.info.update(phase="状态查询完成", values=[[v, None, None, None, None] for v in raw])
            elif action == "zero":
                if body.get("aligned") is not True:
                    raise ValueError("请先确认已支撑并对齐 URDF 零位")
                if self.port:
                    cfg = dm.zero(self.config, self.port)
                    raw = [a["zero"] for a in cfg["axes"]]
                else:
                    self.sim_zero = raw = [0.0]*6
                self.info.update(calibrated=True, phase="已记录软件零点",
                                 values=[[v, v, 0, None, None] for v in raw])
            elif action in ("preview", "start"):
                args = self.setup(body)
                cfg, scale, limit, duration = args
                pose = number(body.get("pose", 0), -60, 60) if not self.port else 0
                sim = [0., math.radians(pose), 0., 0., 0., 0.]
                if action == "preview":
                    raw = dm.capture(self.port, 3) if self.port else sim
                    self.update(raw, cfg["axes"], scale, limit)
                    self.info.update(phase="预览 · 无输出", calibrated=True)
                    self.preview = (args, sim, raw, NOW())
                else:
                    if not old or old[:2] != (args, sim) or NOW()-old[3] > 30:
                        raise ValueError("参数已变更或预览过期，请重新预览")
                    if self.port:
                        if not self.permit or body.get("confirm") != "ENABLE-6":
                            raise ValueError("需本机授权并再次确认")
                        validate(cfg, self.port)
                        g = cfg["gravity"]
                        if scale > g["max_scale"] or duration > g["max_seconds"]:
                            raise ValueError("超出已批准的缩放或时长")
                        self.permit = False
                        self.info["permit"] = False
                    self.cancel.clear()
                    if epoch != self.stop_epoch:
                        raise ValueError("启动已取消")
                    self.owner = secrets.token_urlsafe(24)
                    self.deadline = NOW()+1.0
                    self.info.update(phase="启动检查", running=True)
                    self.worker = threading.Thread(target=self.loop, args=(*args, old[2]))
                    self.worker.start()
                    return self.owner
            else:
                raise ValueError("未知操作")
        finally:
            self.lock.release()

    def loop(self, cfg, scale, limit, duration, raw):
        bus = None
        armed = False
        error = ""
        try:
            axes = cfg["axes"]
            if self.port:
                bus = serial.Serial(self.port, 921600, exclusive=True, timeout=0.003, write_timeout=0.015)
                bus.reset_input_buffer()
                fresh = exchange(bus, b"".join(dm.request(i) for i in IDS), 0)
                if any(abs(v-r) > 0.01 or abs(v-a["zero"]) > 0.05
                       for v, r, a in zip(fresh, raw, axes)):
                    raise ValueError("位置改变或未在零位附近")
                self.update(fresh, axes, scale, limit, True)
                if self.cancel.is_set() or NOW() >= self.deadline:
                    raise ValueError("已取消启动")
                armed = True
                raw = exchange(bus, mode(0xfc), 1)
                if any(abs(v-r) > .01 for v,r in zip(raw, fresh)):
                    raise ValueError("使能期间位置变化过大")
            self.info.update(phase="补偿运行中" if bus else "模拟计算中")
            begin = last = NOW()
            count = 0
            while not self.cancel.is_set():
                now = NOW()
                if now >= self.deadline:
                    raise TimeoutError("网页心跳中断")
                if now - begin >= duration:
                    break
                if bus and now-last > 0.06:
                    raise TimeoutError("控制周期超时")
                last = now
                vals = self.update(raw, axes, scale, limit, True)
                if bus:
                    frames = b"".join(command(a, r, v[-1]) for a, r, v in zip(axes, raw, vals))
                    if self.cancel.is_set() or NOW() >= begin+duration:
                        break
                    if NOW() >= self.deadline or NOW()-now > 0.02:
                        raise TimeoutError("指令过期")
                    raw = exchange(bus, frames, 1)
                    self.info["sent"] = [v[-1] for v in vals]
                count += 1
                self.info.update(seconds=round(now-begin, 1), hz=round(count/(NOW()-begin), 1) if count>5 else 0)
                self.cancel.wait(max(0, 0.02-(NOW()-now)))
        except Exception as exc:
            error = str(exc)
        finally:
            if bus:
                try:
                    if armed:
                        exchange(bus, mode(0xfd), 0, stopping=True)
                except Exception as exc:
                    error += f" 失能未确认，请使用独立急停并检查设备：{exc}"
                finally:
                    bus.close()
            self.owner = None
            self.info.update(phase="异常停止" if error else "已停止", running=False, error=error, hz=0, sent=None)


class Web(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, code, obj):
        html = isinstance(obj, bytes)
        data = obj if html else json.dumps(obj, allow_nan=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", ("text/html" if html else "application/json")+"; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.headers.get("Host") != self.server.host:
            return self.reply(403, {})
        if self.path == "/":
            return self.reply(200, Path(__file__).with_name("gravity.html").read_bytes())
        if self.path == "/status" and self.headers.get("X-Session") == self.server.key:
            return self.reply(200, self.server.ctrl.info.copy())
        self.reply(403, {})

    def do_POST(self):
        if (self.headers.get("Host") != self.server.host
                or self.headers.get("Origin") != "http://" + self.server.host
                or self.headers.get("X-Session") != self.server.key
                or self.headers.get_content_type() != "application/json"):
            return self.reply(403, {})
        try:
            size = int(self.headers["Content-Length"])
            if not 1 <= size <= 2048:
                raise ValueError("无效请求")
            self.connection.settimeout(2)
            body = json.loads(self.rfile.read(size))
            if not isinstance(body, dict):
                raise ValueError("无效参数")
            owner = self.server.ctrl.act(self.path[1:], body)
            self.reply(200, {"owner": owner})
        except Exception as exc:
            self.reply(400, {"error": str(exc)})


def server(ctrl, port):
    srv = ThreadingHTTPServer(("127.0.0.1", port), Web)
    srv.host = "127.0.0.1:" + str(srv.server_port)
    srv.ctrl, srv.key = ctrl, secrets.token_urlsafe(32)
    return srv


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port")
    parser.add_argument("--allow-output", action="store_true")
    args = parser.parse_args()
    if args.allow_output:
        if not args.port or not sys.stdin.isatty():
            parser.error("授权需现场终端和串口")
        validate(json.loads(CONFIG.read_text()), args.port)
        if input("核实硬急停、防坠、看门狗、量程、方向、行程与负载。单次授权请输入 GRAVITY-6：") != "GRAVITY-6":
            return
    rclpy.init()
    node = rclpy.create_node("mockway_gravity")
    publisher = node.create_publisher(JointState, "/mockway/gravity/model", 1)

    def publish(q, gravity):
        msg = JointState()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.name, msg.position, msg.effort = NAMES, q, gravity
        publisher.publish(msg)

    ctrl = Control(args.port, args.allow_output, publish=publish)
    with server(ctrl, 8081) as srv:
        print(f"仅本机访问，不要分享此链接：http://{srv.host}/#{srv.key}", flush=True)
        srv.timeout = 0.2
        try:
            while rclpy.ok():
                srv.handle_request()
                rclpy.spin_once(node, timeout_sec=0)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            with ctrl.lock:
                ctrl.permit = False
                ctrl.cancel.set()
            if ctrl.worker:
                ctrl.worker.join()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
