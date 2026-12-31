#!/usr/bin/env python3
import json
import os
import pty
import select
import tempfile
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path
import numpy as np

import gravity as g


def check():
    ctrl = g.Control()
    body = dict(scale=0.1, limit=0.2, duration=3, pose=15, aligned=True)
    with g.server(ctrl, 0) as server:
        threading.Thread(target=server.serve_forever, daemon=True).start()
        url = "http://" + server.host
        def act(action, auth=True):
            req = urllib.request.Request(url + "/" + action, json.dumps(body).encode(),
                headers={"Content-Type":"application/json","X-Session":server.key if auth else "",
                         "Origin":url})
            with urllib.request.urlopen(req, timeout=3) as response:
                return json.load(response)
        try:
            act("zero", False)
            raise AssertionError("missing session")
        except urllib.error.HTTPError as err:
            assert err.code == 403
        act("scan")
        act("zero")
        act("preview")
        values = np.array(ctrl.info["values"])
        assert abs(values[1,2] - np.pi/12) < 1e-7
        assert np.max(np.abs(values[:,3])) > 0.1 and np.max(np.abs(values[:,4])) <= 0.2
        print("gravity", values[:,3].round(4), "ff", values[:,4].round(4))
        act("start")
        ctrl.worker.join(2)
        assert not ctrl.info["running"] and "心跳" in ctrl.info["error"]
        act("preview")
        act("start")
        act("stop")
        ctrl.worker.join(1)
        assert not ctrl.info["running"] and not ctrl.info["error"]
        server.shutdown()

    with tempfile.TemporaryDirectory() as folder:
        master, slave = pty.openpty()
        port = os.ttyname(slave)
        path = Path(folder) / "arm.json"
        ctrl = g.Control(port, config=path)
        sent = []
        broken = threading.Event()
        shutdown = threading.Event()

        def adapter():
            buf = b""
            state = 0
            while not shutdown.is_set():
                if not select.select([master], [], [], 0.1)[0]:
                    continue
                buf += os.read(master, 1024)
                while len(buf) >= 30:
                    frame, buf = buf[:30], buf[30:]
                    sent.append(frame)
                    data = frame[21:29]
                    i = frame[13]
                    if i == 255:
                        i = data[0]
                    elif data == b"\xff"*7+b"\xfc":
                        state = 1
                    elif data == b"\xff"*7+b"\xfd":
                        state = 0
                    elif broken.is_set() and i == 2:
                        continue
                    os.write(master, bytes([0xaa,0x11,0,0,0,0,0,i+16*state,128,0,127,247,255,25,30,85]))
        t = threading.Thread(target=adapter, daemon=True)
        t.start()
        try:
            ctrl.act("zero", body)
            ctrl.act("preview", body)
            try:
                ctrl.act("start", body)
                raise AssertionError("permit missing")
            except ValueError:
                pass
            assert all(f[13:15] == b"\xff\x07" for f in sent)
            cfg = json.loads(path.read_text())
            cfg.update(verified=True,gravity=dict(verified=True,max_scale=0.2,max_seconds=5))
            for a in cfg["axes"]:
                a.update(kp=1,kd=1,travel=.2,gravity_kd=.4,ff_limit=.1)
            path.write_text(json.dumps(cfg))
            body.update(confirm="ENABLE-6")
            for failure in (False,True):
                ctrl = g.Control(port, True, config=path)
                ctrl.act("preview", body)
                ctrl.act("start", body)
                time.sleep(.16)
                if failure:
                    broken.set()
                else:
                    ctrl.act("stop", {})
                ctrl.worker.join(2)
                assert not ctrl.info["running"] and not ctrl.permit
                assert bool(ctrl.info["error"]) == failure, ctrl.info
                assert b"".join(sent[-6:]) == g.mode(0xfd)
                assert any(f[13] == 1 and f[25] == 0 for f in sent)
        finally:
            shutdown.set()
            t.join()
            os.close(slave)
            os.close(master)
    print("PASS: gravity HTTP, preview, PTY, permission, explicit stop, loss of heartbeat/feedback, disable x6.")


if __name__ == "__main__":
    check()
