#!/usr/bin/env python3
"""Stage only distributable files, never a development workspace or device data."""
import base64
import hashlib
import xml.etree.ElementTree as ET
import os
from pathlib import Path
import shutil
import subprocess
import sys

here = Path(__file__).resolve().parent
repo = here.parent.parent
dest = Path(sys.argv[1]).resolve()
root = dest / "usr/share/mockway-ros2"
src = root / "src"

def copy(path, out):
    out.parent.mkdir(parents=True, exist_ok=True)
    data = path.read_bytes()
    if path.suffix.lower() not in {".jpg", ".png", ".stl", ".woff", ".woff2", ".ico", ".ttf", ".webp"} and b"\0" not in data:
        data = data.replace(b"\r\n", b"\n")
    if not out.exists() or out.read_bytes() != data:
        out.write_bytes(data)
    out.chmod(0o755 if path.name == "mockway" or path.suffix == ".py" else 0o644)

def tree(base, out):
    for p in sorted(base.rglob("*")):
        if p.is_file() and not p.is_symlink() and "__pycache__" not in p.parts and p.suffix != ".pyc":
            copy(p, out / p.relative_to(base))

for package, items in {
    "mockway_description": ["meshes", "urdf"],
    "mockway_moveit_servo": ["config", "scripts", "launch", "src"],
    "mockway_bringup": ["launch"],
    "moveit_mockway_config": ["config", "launch", ".setup_assistant"],
    "mockway_lua_moveit": ["include", "src", "lua", "launch", "ui/public", "ui/src",
                           "ui/index.html", "ui/vite.config.js", "ui/package.json", "ui/package-lock.json"],
    "dmmotor_hardware_interface": ["dmmotor_hardware_interface.xml"],
}.items():
    for name in ["CMakeLists.txt", "package.xml", *items]:
        f = repo / package / name
        (tree if f.is_dir() else copy)(f, src / package / name)

# The release driver takes its per-arm data exclusively from the verified calibration.
# Do not ship the upstream adapter, conflicting gains and numeric motor types as active settings.
xml = src / "moveit_mockway_config/config/mockway_description.ros2_control.xacro"
ET.register_namespace("xacro", "http://www.ros.org/wiki/xacro")
tree_xml = ET.parse(xml)
for parent in tree_xml.findall(".//joint") + tree_xml.findall(".//{http://www.ros.org/wiki/xacro}unless"):
    for param in parent.findall("param"):
        parent.remove(param)
tree_xml.write(xml, encoding="utf-8", xml_declaration=True)
desc = src / "dmmotor_hardware_interface/dmmotor_hardware_interface.xml"
plugin = ET.parse(desc)
plugin.find("class/description").text = "DaMiao serial USB-CAN, six calibrated axes, MIT position commands only."
plugin.write(desc, encoding="utf-8", xml_declaration=True)

ui = src / "mockway_lua_moveit/ui"
modules = ui / "node_modules"
if os.environ.get("MOCKWAY_NODE_MODULES"):
    modules.symlink_to(Path(os.environ["MOCKWAY_NODE_MODULES"]).resolve(), target_is_directory=True)
else:
    subprocess.run(["npm", "ci", "--no-audit", "--no-fund"], cwd=ui, check=True)
try:
    subprocess.run(["npm", "run", "build"], cwd=ui, check=True)
    for name in ["vue", "three", "urdf-loader", "blockly", "@vue/runtime-core", "@vue/runtime-dom",
                 "@vue/reactivity", "@vue/shared", "@vue/compiler-core", "@vue/compiler-dom", "entities",
                 "estree-walker", "magic-string", "source-map-js", "@babel/parser"]:
        for license_file in (modules / name).glob("LICENSE*"):
            if license_file.is_file():
                copy(license_file, root / "licenses" / name / license_file.name)
finally:
    if modules.is_symlink():
        modules.unlink()
    else:
        shutil.rmtree(modules)

copy(here / "damiao.cpp", src / "dmmotor_hardware_interface/src/dmmotor_hardware_interface.cpp")
copy(here / "control", dest / "DEBIAN/control")
copy(repo / "LICENSE", dest / "usr/share/doc/mockway-ros2/copyright")
copy(repo / "LICENSE", root / "LICENSE")
for item in ["mockway", "commission.py", "gravity.py", "gravity.html", "README.md"]:
    copy(here / item, root / item)
manual = (here / "manual.html").read_text()
for name in ["cover.jpg", "moveit_demo.png", "calibrate_joint.jpg", "electrical_topology.png"]:
    mime = "png" if name.endswith("png") else "jpeg"
    image = base64.b64encode((repo / "doc/img" / name).read_bytes()).decode("ascii")
    manual = manual.replace('src="../../doc/img/' + name + '"', f'src="data:image/{mime};base64,{image}"')
(root / "manual.html").write_text(manual)
link = dest / "usr/bin/mockway"
link.parent.mkdir(parents=True, exist_ok=True)
if not link.is_symlink():
    link.symlink_to("../share/mockway-ros2/mockway")
with (root / "manifest.sha256").open("w") as sums:
    for f in sorted(root.rglob("*")):
        if f.is_file() and f.name != "manifest.sha256":
            print(hashlib.sha256(f.read_bytes()).hexdigest(), " " + str(f.relative_to(root)), file=sums)
