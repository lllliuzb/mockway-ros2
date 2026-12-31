#!/bin/bash
# Maintainer entry: Linux, dpkg-deb, Python 3 and Node 22+.
set -euo pipefail
cd "$(dirname "$0")"
out=$(realpath -m "${1:-../../../Mockway-1.1-Ubuntu-24.04}")
mkdir -p "$out"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
python3 stage.py "$tmp/pkg"
version=$(awk '/^Version:/ {print $2}' control)
name=mockway-ros2_${version}
deb=${name}_all.deb
run=${name}_ubuntu24.04.run
dpkg-deb --build --root-owner-group -Zxz -z4 "$tmp/pkg" "$tmp/$deb"
hash=$(sha256sum "$tmp/$deb" | cut -d' ' -f1)
sed "s/__SHA256__/$hash/" install.sh > "$tmp/$run"
cat "$tmp/$deb" >> "$tmp/$run"
chmod 755 "$tmp/$run"
cp "$tmp/pkg/usr/share/mockway-ros2/manual.html" "$tmp/Mockway-Control-Manual.html"
cp README.md "$tmp/README.md"
cd "$tmp"
sha256sum "$run" "$deb" Mockway-Control-Manual.html README.md > SHA256SUMS
bash "$run" --extract "$tmp/probe"
(cd probe/usr/share/mockway-ros2 && sha256sum --quiet -c manifest.sha256)
bash "$run" --check | grep -E 'newly installed|^Inst mockway'
cp "$run" "$deb" Mockway-Control-Manual.html README.md SHA256SUMS "$out/"
cd "$out"
sha256sum --check SHA256SUMS
du -h "$run" "$deb"
