#!/usr/bin/env python3
"""End-to-end on an isolated local domain, only after verifying the mock plugin."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from sensor_msgs.msg import JointState


def smoke(cli):
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        os.environ["MOCKWAY_HTTP_PORT"] = str(s.getsockname()[1])
    url = "http://127.0.0.1:" + os.environ["MOCKWAY_HTTP_PORT"]
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    rclpy.init()
    node = rclpy.create_node("mockway_qa")
    state = {}
    node.create_subscription(JointState, "/joint_states",
                             lambda msg: state.update(zip(msg.name, msg.position)), 10)

    def wait(fn, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if fn():
                return
        raise RuntimeError(f"timeout: {fn}, last state: {state}")

    def get(srv, name):
        c = node.create_client(srv, "/controller_manager/" + name)
        assert c.wait_for_service(timeout_sec=40), name
        future = c.call_async(srv.Request())
        wait(future.done, 15)
        return future.result()

    def active():
        response = get(ListControllers, "list_controllers")
        return {"joint_state_broadcaster", "mockway_group_controller"} <= {
            c.name for c in response.controller if c.state == "active"}

    def ready():
        try:
            with opener.open(url, timeout=2) as res:
                return b"/assets/" in res.read()
        except OSError:
            return False

    def move(script, target):
        req = urllib.request.Request(url + "/api/lua", json.dumps({"script": script}).encode(),
                                     headers={"Content-Type": "application/json"})
        with opener.open(req, timeout=45) as res:
            result = json.load(res)
            print("Lua", result, flush=True)
            assert result["success"] and "true" in result["output"]
        wait(lambda: abs(state["joint1"] - target * 3.14159265/180) < 0.002, 10)
        with opener.open(url + "/api/joints", timeout=4) as stream:
            event = json.loads(stream.readline().decode().split("data: ")[1])
            assert len(event["joints"]) == 6 and abs(event["joints"][0] - target) < 0.12, event
            print("SSE (degrees)", event["joints"], flush=True)

    log = Path.home() / "smoke.log"
    try:
        for _ in range(15):
            rclpy.spin_once(node, timeout_sec=0.1)
        assert not state and "controller_manager" not in node.get_node_names()
        with log.open("w") as out:
            proc = subprocess.Popen([cli, "sim"], start_new_session=True, stdout=out, stderr=subprocess.STDOUT)
        try:
            wait(lambda: len(state) == 6, 70)
            wait(active, 45)
            hw = get(ListHardwareComponents, "list_hardware_components").component
            assert len(hw) == 1 and hw[0].plugin_name == "mock_components/GenericSystem", hw
            print("PASS: both controllers active, GenericSystem, 6 states.", flush=True)
            wait(ready, 45)
            assert proc.poll() is None
            wait(lambda: "servo_node" in node.get_node_names() and "move_group" in node.get_node_names(), 35)
            time.sleep(2)
            try:
                opener.open(urllib.request.Request(url+"/api/config", headers={"Origin":"https://example.org"}))
                raise AssertionError("unexpected origin accepted")
            except urllib.error.HTTPError as err:
                assert err.code == 403
            move("SetVelScale(0.1); SetAccScale(0.1); print(MoveJ({5,0,0,0,0,0}))", 5)
            move('print(MoveNamed("home"))', 0)
            print("PASS: Web, cross-origin guard, Servo, MoveIt + trajectory controller + feedback.", flush=True)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print("ROS log:", log, flush=True)


if __name__ == "__main__":
    smoke(sys.argv[1])
