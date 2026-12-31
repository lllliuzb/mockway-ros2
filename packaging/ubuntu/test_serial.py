#!/usr/bin/env python3
"""Pseudo-TTY tests. No physical device paths or external ROS nodes."""
import json
import os
from pathlib import Path
import pty
import select
import subprocess
import sys
import tempfile
import threading

import commission as dm


def test():
    with tempfile.TemporaryDirectory() as home:
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        seen = []
        stop = threading.Event()

        def adapter():
            pending = b""
            while not stop.is_set():
                if not select.select([master], [], [], 0.1)[0]:
                    continue
                pending += os.read(master, 4096)
                while len(pending) >= 30:
                    packet, pending = pending[:30], pending[30:]
                    seen.append(packet)
                    i = packet[21]
                    if fault[0] == "miss" and i == 6:
                        continue
                    state = 0x10 if fault[0] == "enabled" else 0
                    if fault[0] == "fault":
                        state = 0x80
                    p = 0x80 + (5 if fault[0] == "moving" and len(seen) % 12 < 6 else 0)
                    response = bytes([0xaa, 0x11, 0, int(fault[0]=="master"), 0, 0, 0,
                                      state | i, p, 0, 0x7f, 0xf7, 0xff, 30, 29, 0x55])
                    os.write(master, b"test\xaa" + response[:5])
                    os.write(master, response[5:])

        fault = [""]
        th = threading.Thread(target=adapter, daemon=True)
        th.start()

        def run(ok, *args):
            cmd = [sys.executable, dm.__file__, *args]
            r = subprocess.run(cmd, env=dict(os.environ, HOME=home), capture_output=True, timeout=12)
            assert (r.returncode == 0) == ok, (args, r.stdout, r.stderr)
        cfg = Path(home, ".config/mockway-ros2/arm.json")
        run(True, "scan", path)
        run(False, "zero", path)
        for fault[0] in ("miss", "enabled", "fault", "master", "moving"):
            run(False, "zero", path, "--at-urdf-zero")
            assert not cfg.exists()
        fault[0] = ""
        run(True, "zero", path, "--at-urdf-zero")
        orig = cfg.read_bytes()
        run(False, "zero", path, "--at-urdf-zero")
        run(False, "check")
        assert cfg.read_bytes() == orig
        doc = json.loads(orig)
        assert not doc["verified"] and all(abs(j["zero"]) < 0.001 for j in doc["axes"])
        doc["verified"] = True
        for j in doc["axes"]:
            j.update(kp=1, kd=1, travel=0.1)
        dm.verify(doc)
        doc["axes"][0]["travel"] = 3.15
        try:
            dm.verify(doc)
            raise AssertionError("base limit")
        except ValueError:
            pass
        stop.set()
        th.join()
        os.close(slave)
        os.close(master)
        assert seen and all(p == dm.request(p[21]) and 1 <= p[21] <= 6 and
                            p[13:15] == b"\xff\x07" and p[23] == 0xcc for p in seen)
        print("PASS: PTY, scan, 15-sample zero, disabled/missing/fault/movement/master, overwrite and base guard.", len(seen), "queries")


if __name__ == "__main__":
    test()
