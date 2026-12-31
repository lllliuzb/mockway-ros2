# Mockway 六轴机械臂 | Ubuntu 24.04 · ROS 2 Jazzy

面向 DaMiao USB-CAN 的发行版 1.1.0-1，基于 [Jelatine/mockway_robotics](https://github.com/Jelatine/mockway_robotics)。在 ROS 2 Jazzy 中集成 MoveIt 2、Servo、自动软件零点采集和 Pinocchio 重力补偿。

[下载完整安装包](https://github.com/lllliuzb/mockway-ros2/releases/download/v1.1.0/Mockway-ROS2-Jazzy-1.1.0.zip) · [下载页](https://github.com/lllliuzb/mockway-ros2/releases/tag/v1.1.0)
建议先打开同目录的 **Mockway-Control-Manual.html**，图片已内嵌，可离线看、打印成 PDF。

## 一次安装

将 .run 文件放入 Ubuntu，在文件所在目录打开终端，以普通用户执行：

```bash
bash mockway-ros2_1.1.0-1_ubuntu24.04.run
```

需要联网、sudo 和可用的 Ubuntu 24.04 软件源。脚本会校验内嵌 .deb、按需添加官方 ROS 源、APT 安装依赖和源码，在个人目录编译，自检后结束。不接电机也能安装。请勿用 sudo bash 运行，不需要先激活 Conda。若同目录包含全部交付文件，可先运行 `sha256sum -c SHA256SUMS`。

## 先模拟

```bash
mockway doctor
mockway sim
```

浏览器访问 http://127.0.0.1:8080/ ，另开终端运行 `mockway status`。需要 RViz 的话，先 Ctrl+C 停掉 sim，再用 `mockway rviz`。两者不要同时运行。`mockway jog` 只连接模拟域。

## 网页零点与重力补偿

退出其他控制程序后运行 `mockway gravity`，打开当前终端打印的完整本机链接（含 # 后的会话码，端口 8081）。默认模拟，不需要电机。读取六轴 → 确认模拟零位 → 采集零点 → 预览力矩 → 开始模拟 → 停止。可改变模拟 J2 姿态，比较方向、缩放及前馈上限。

`mockway gravity --port /dev/ttyACM0` 是实机只读模式，端口按实际情况替换。采集前必须支撑并手工对齐 URDF 零位。自动采集 15 轮中位数，存入 `~/.config/mockway-ros2/arm.json`，不覆盖已有文件，不写驱动器。实机补偿另需核验配置及现场双重确认，详见手册 05。网页不能代替急停，禁止无人值守。安装和普通预览不使能电机。

## 安装方式二选一

- **.run** 内含完整项目 .deb，推荐使用。`--check` 校验文件和系统并模拟 APT 依赖，不会配置软件源。`--extract 新目录` 只解包，便于审阅。
- **.deb** 适合已经配置 ROS 2 Jazzy APT 源的 Ubuntu：`sudo apt install ./mockway-ros2_1.1.0-1_all.deb` 后以普通用户运行 `mockway build`。不要重复安装两种文件。
- 卸载：停止程序后 `sudo apt remove mockway-ros2`。保留用户配置、构建目录和共享 ROS 依赖。
- 手册路径：`mockway manual`。构建日志：`~/.local/share/mockway-ros2/jazzy/log/latest_build`。

## 实机界限

默认仅模拟。`mockway scan /dev/ttyACM0` 仅查询 ID 1–6，先确认实际端口。不要套用旧零点。电机型号、MIT 量程、方向、增益、行程、独立急停、防坠与看门狗须在现场验证。实机位置控制和补偿服务互斥，均未做真机验收。J1 模型范围 ±3.14 rad，实际线束可能要求更小范围。不要直接照搬旧 GitHub 实机启动命令。

## 维护与验证

仓库源代码位于 `packaging/ubuntu` 与六个 ROS 2 目录。发行版以 `stage.py` 为准，替换为专用达妙插件，避免旧适配器和默认参数。Ubuntu 24.04 安装 dpkg-dev、Python 3、Node.js 22.12+ 和 npm，配置 Jazzy APT 源并更新索引，从源码根运行 `bash packaging/ubuntu/release.sh`。如在 Windows 检出后转入 Linux，请确保脚本换行为 LF。

安装后在已加载 Jazzy 并 source 用户工作区的环境中，执行 `python3 packaging/ubuntu/test_serial.py`、`python3 packaging/ubuntu/test_gravity.py`。测试使用虚拟串口和模拟姿态，不连接实体设备。原项目授权见 LICENSE，第三方依赖遵循各自许可。
