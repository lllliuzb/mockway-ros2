#!/bin/bash
# Self-extracting .run: the release builder appends the Debian archive after the marker.
set -eo pipefail
export PATH=/usr/bin:/bin LC_ALL=C.UTF-8
name=mockway-ros2
expected=__SHA256__
mode=${1:---install}
case "$mode" in
  --install|--check|--extract) ;;
  *) echo "用法: bash $0 [--check | --extract 目标目录]"; exit 2;;
esac
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
deb="$tmp/mockway-ros2.deb"
line=$(awk '/^__DEB__$/ {print NR+1; exit}' "$0")
[[ -n $line ]] || { echo "请使用打包好的 .run 文件"; exit 1; }
tail -n +"$line" "$0" > "$deb"
echo "$expected  $deb" | sha256sum --check
[[ $(dpkg-deb -f "$deb" Package) == "$name" ]]
if [[ $mode == --extract ]]; then
  [[ $# == 2 && ! -e $2 ]] || { echo "请指定不存在的新目录"; exit 2; }
  dpkg-deb -x "$deb" "$2"
  echo "已解包，不安装: $2"
  exit 0
fi
source /etc/os-release
[[ $ID == ubuntu && $VERSION_CODENAME == noble ]] || { echo "仅面向 Ubuntu 24.04 (noble)"; exit 1; }
case "$(dpkg --print-architecture)" in amd64|arm64) ;; *) echo "需要 amd64 或 arm64"; exit 1;; esac
if [[ $mode == --check ]]; then
  echo "安装文件与系统匹配。以下仅模拟 APT，未配置 ROS 源或未更新索引时可能缺包。"
  apt-get -s --no-remove install "$deb"
  exit 0
fi
(( EUID != 0 )) || { echo "请用普通用户运行，脚本会按需调用 sudo"; exit 1; }
echo "安装 Mockway ROS 2 Jazzy。将联网配置软件源、安装依赖并在个人目录编译。不会启动电机。"
sudo -v
sudo apt-get update
sudo apt-get install -y --no-remove ca-certificates curl software-properties-common
if ! apt-cache show liblua5.4-dev >/dev/null 2>&1; then
  sudo add-apt-repository -y universe
  sudo apt-get update
fi
if ! apt-cache show ros-jazzy-ros-base >/dev/null 2>&1; then
  curl --proto '=https' --proto-redir '=https' -fsSL --retry 3 \
    https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest -o "$tmp/meta"
  python3 -I - "$tmp/meta" > "$tmp/asset" <<'PY'
import sys,json,re
data=json.load(open(sys.argv[1]))
tag=data['tag_name']
if not re.fullmatch(r'[0-9]+\.[0-9]+\.[0-9]+',tag):
    sys.exit("ROS 源版本格式异常")
name=f"ros2-apt-source_{tag}.noble_all.deb"
asset=next(a for a in data['assets'] if a['name']==name)
digest=asset.get("digest") or ""
if not re.fullmatch("sha256:[0-9a-f]{64}", digest):
    sys.exit("未取得官方软件源安装包的 SHA256，请按 ROS 2 官方文档配置软件源。")
print(f"https://github.com/ros-infrastructure/ros-apt-source/releases/download/{tag}/{name}",digest[7:])
PY
  read -r url hash < "$tmp/asset"
  curl --proto '=https' --proto-redir '=https' -fsSL --retry 3 "$url" -o "$tmp/ros-source.deb"
  echo "$hash  $tmp/ros-source.deb" | sha256sum --check
  [[ $(dpkg-deb -f "$tmp/ros-source.deb" Package) == ros2-apt-source ]]
  sudo dpkg -i "$tmp/ros-source.deb"
  sudo apt-get update
fi
sudo apt-get install -y --no-remove --reinstall "$deb"
unset MOCKWAY_CURRENT_ROS MOCKWAY_WS
/usr/bin/mockway build
echo "完成。模拟启动: mockway sim    图形界面: mockway rviz    标定及补偿模拟: mockway gravity    文档: mockway manual"
exit 0
__DEB__
