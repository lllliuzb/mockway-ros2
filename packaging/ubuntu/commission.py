#!/usr/bin/env python3
"""Only 0x7ff status queries. No enable, control, clearing or persistent writes."""
import argparse
import datetime as dt
import json
import math
from pathlib import Path
import statistics
import time

import serial


def request(i):
    return bytes.fromhex("55 AA 1E 03 01 00 00 00 0A 00 00 00 00 FF 07 00 00 00 08 00 00") + bytes(
        [i, 0, 0xCC, 0, 0, 0, 0, 0, 0])


def decode(packet):
    d = packet[7:15]
    i = d[0] & 15
    v = ((d[3] << 4 | d[4] >> 4) * 2 / 4095 - 1) * (8 if i in (2, 3) else 30)
    return dict(id=i, master=int.from_bytes(packet[3:7], "little"), state=d[0] >> 4,
                raw=round(int.from_bytes(d[1:3], "big") * 25 / 65535 - 12.5, 7),
                velocity=round(v, 5), mos=d[6], motor=d[7])


def sample(port, i):
    port.reset_input_buffer()
    if port.write(request(i)) != 30:
        raise OSError("串口写入不完整")
    end = time.monotonic() + 0.15
    buf = bytearray()
    while time.monotonic() < end:
        buf.extend(port.read(min(512, port.in_waiting or 1)))
        while len(buf) >= 16:
            if buf[:2] != b"\xaa\x11" or buf[15] != 0x55:
                del buf[0]
                continue
            packet, buf = buf[:16], buf[16:]
            item = decode(packet)
            if item["id"] != i:
                continue
            return item


def capture(path, count):
    if not Path(path).is_char_device() or not path.startswith("/dev/"):
        raise ValueError("需要 Linux 串口设备，如 /dev/ttyACM0")
    with serial.Serial(path, 921600, timeout=0.01, write_timeout=0.1, exclusive=True) as port:
        rows = []
        for _ in range(count):
            row = [sample(port, i) for i in range(1, 7)]
            if not rows:
                for i, item in enumerate(row, 1):
                    print(item if item else f"ID {i} 无应答")
            if not all(row):
                raise ValueError("未收到完整六轴反馈")
            if any(p["state"] or p["master"] != 0 or abs(p["velocity"]) > 0.05 for p in row):
                raise ValueError("要求 Master=0、全部失能、无故障且静止")
            rows.append(row)
            time.sleep(0.03)
    result = []
    for series in zip(*rows):
        angles = [s["raw"] for s in series]
        if max(angles) - min(angles) > 0.01:
            raise ValueError(f"ID {series[0]['id']} 位置变化过大")
        result.append(statistics.median(angles))
    return result


def model(i):
    return "DM4340" if i in (2, 3) else "DM_J4310_2EC"


def verify(cfg):
    if cfg["verified"] is not True or len(cfg["axes"]) != 6:
        raise ValueError("请先按手册逐轴验证，禁止直接启用假设配置")
    for i, a in enumerate(cfg["axes"], 1):
        if (a["id"] != i or a["master"] != 0 or a["model"] != model(i)
                or a["dir"] not in (-1, 1) or type(a["dir"]) is not int
                or not all(type(a[k]) in (int, float) and math.isfinite(a[k])
                           for k in ("zero", "kp", "kd", "travel"))
                or not 0.13 <= a["kp"] <= 500 or not 0.002 <= a["kd"] <= 5
                or not 0 < a["travel"] <= (3.14 if i in (1, 3) else 6.28)
                or abs(a["zero"]) + a["travel"] >= 12.5):
            raise ValueError(f"J{i} 参数与发行版不符或尚未填写")


def zero(file, path):
    if file.exists():
        raise ValueError(f"拒绝覆盖 {file}，请先备份并移走旧文件")
    angles = capture(path, 15)
    cfg = dict(verified=False, port=path, captured=dt.datetime.now().astimezone().isoformat(),
               gravity=dict(verified=False, max_seconds=None, max_scale=None),
               axes=[dict(id=i, master=0, model=model(i), zero=angle, dir=-1 if i == 3 else 1,
                          kp=None, kd=None, travel=None, gravity_kd=None, ff_limit=None)
                     for i, angle in enumerate(angles, 1)])
    file.parent.mkdir(exist_ok=True, parents=True)
    with file.open("x") as stream:
        json.dump(cfg, stream, indent=2, allow_nan=False)
        stream.write("\n")
    return cfg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["scan", "zero", "check"])
    ap.add_argument("port", nargs="?")
    ap.add_argument("--at-urdf-zero", action="store_true")
    args = ap.parse_args()
    file = Path.home() / ".config/mockway-ros2/arm.json"
    if args.action == "check":
        cfg = json.loads(file.read_text())
        verify(cfg)
        for raw, axis in zip(capture(cfg["port"], 7), cfg["axes"]):
            if abs(raw - axis["zero"]) > min(0.05, axis["travel"]):
                raise ValueError(f"ID {axis['id']} 不在标定零位附近")
        return
    if not args.port:
        ap.error("缺少串口路径")
    if args.action == "scan":
        capture(args.port, 1)
        return
    if not args.at_urdf_zero:
        ap.error("先支撑各轴并按 URDF 手工对齐，确认后加 --at-urdf-zero")
    zero(file, args.port)
    print(f"已记录软件零点：{file}。实机仍锁定，型号和方向为假设。")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError, serial.SerialException) as exc:
        raise SystemExit(f"检查未通过：{exc}") from exc
