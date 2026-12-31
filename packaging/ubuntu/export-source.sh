#!/bin/bash
# Build a clean source tree using precisely the packages selected by stage.py.
set -euo pipefail
cd "$(dirname "$0")"
out=$(realpath -m "$1")
deb=$(realpath "$2")
test ! -e "$out"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
dpkg-deb -x "$deb" "$tmp"
base="$tmp/usr/share/mockway-ros2"
(cd "$base" && sha256sum --quiet -c manifest.sha256)
mkdir -p "$out/packaging/ubuntu" "$out/doc/img"
tar --exclude='mockway_lua_moveit/ui/dist' -C "$base/src" -cf - . | tar -C "$out" -xf -
cp "$base/LICENSE" "$base/README.md" "$out/"
cp ../../doc/img/{cover.jpg,moveit_demo.png,calibrate_joint.jpg,electrical_topology.png} "$out/doc/img/"
cp README.md control stage.py install.sh release.sh mockway manual.html damiao.cpp \
   commission.py gravity.py gravity.html test_serial.py test_gravity.py smoke.py \
   print.cjs bundle.ps1 web-fixture.py web-test.cjs export-source.sh \
   public.gitattributes public.gitignore "$out/packaging/ubuntu/"
cp public.gitignore "$out/.gitignore"
cp public.gitattributes "$out/.gitattributes"
find "$out" -type f | wc -l
