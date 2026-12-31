"""Browser integration: no ROS installation needed; never pass in a serial device."""
import sys
from types import ModuleType
from pathlib import Path

for name in ("rclpy", "ament_index_python.packages", "sensor_msgs.msg"):
    sys.modules[name] = ModuleType(name)
sys.modules["sensor_msgs.msg"].JointState = object
sys.modules["ament_index_python.packages"].get_package_share_directory = lambda name: str(
    Path(__file__).resolve().parents[2] / name)

import gravity

with gravity.server(gravity.Control(), 0) as web:
    print(f"http://{web.host}/#{web.key}",flush=True)
    web.serve_forever()
