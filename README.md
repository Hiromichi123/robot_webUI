# jxg-web-server

独立 Web 上位机与管控平台 TCP 桥，从 `rl_sar-w2_recovered_v8.0` 拆出的可独立部署仓库。

从原仓库复制、不依赖其目录结构：

- `src/web_server_main.cpp` —— 进程入口、ROS2 话题桥、系统管理、遥控学习
- `src/platform_bridge.{hpp,cpp}` —— 管控平台 TCP 客户端（遥测上行 / 指令下行 / 运维）
- `src/board_ops.{hpp,cpp}` —— 系统信息、systemd、journalctl 日志流、PTY、文件管理、SLAM 地图
- `src/bms_ble.{hpp,cpp}` —— 电池 BMS 蓝牙（BlueZ / D-Bus）
- `src/web_bridge/web_bridge.{hpp,cpp}` —— 内置 HTTP + WebSocket 服务（无第三方依赖）
- `web/` —— 前端静态控制台（含 vendor、model 等，保持原样）
- `scripts/start_web.sh` —— 自包含启动脚本（ROS 环境兜底 / FastDDS UDP-only / 日志风格）
- `scripts/web_env.conf` —— 服务环境变量（端口、令牌、平台桥）
- `scripts/install_web_service.sh` —— 安装 `jxg-web.service`
- `deploy/jxg-web.service` —— systemd 单元（路径固定为 `/home/jinjiao/jxg-web-server`）
- `fastdds_udp_only.xml` —— FastDDS 仅 UDP 的 profile

纯 CMake 工程（不使用 ament / colcon），仅通过 `find_package` 使用 ROS2 的
`rclcpp` / `std_msgs` / `geometry_msgs`。

## 功能

- 单端口 `0.0.0.0:8088` 同时提供静态控制台、`/ws` WebSocket 遥测/命令、HTTP API
- ROS2 话题桥：订阅 `/rl_real/*` 遥测，发布 `/rl_real/web_cmd_vel`、`/rl_real/command` 等
- 管控平台 TCP 桥：`hello` / `telemetry` / `ack` / `result` / 运维 ops，断线 3 秒自动重连
- 板端运维：WebSSH（PTY）、WebFTP（`/home/jinjiao` 白名单）、systemd 服务与日志、SLAM 地图
- `GET /api/version` 返回版本、构建号、构建时间与工作目录，便于确认部署版本

## 依赖

目标机（大脑板 `192.168.8.137`）需具备：

- ROS2 **lyrical**（`rclcpp` / `std_msgs` / `geometry_msgs`）
- `libsystemd-dev`（sd-bus、systemd 集成）
- `libutil-linux`（PTY 相关，提供 `libutil.so`）
- 编译工具：`build-essential`、`cmake`（≥ 3.16）
- 运行时可选：`bluez`（BMS 蓝牙；无蓝牙硬件时自动降级，不影响 Web 服务）

Ubuntu / Debian 安装示例：

```bash
sudo apt update
sudo apt install -y build-essential cmake libsystemd-dev libutil-linux bluez
# ROS2 lyrical 按板端已有源安装（例如 ros-lyrical-ros-base）
```

缺少 `libsystemd.so` / `libutil.so` 时 CMake 会直接报错并提示对应的 apt 包。

## 编译

先 source ROS 环境，再执行纯 CMake 构建（产物输出到仓库根 `bin/web_server`）：

```bash
cd /home/jinjiao/jxg-web-server
source /opt/ros/lyrical/setup.bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1
```

- `-j1` 为稳妥选择（板端内存有限，避免并行编译 OOM）；资源充足可用 `-j2` / `-j4`
- 每次 CMake 配置时写入 `BUILD_NUMBER`（`%Y%m%d-%H%M` UTC）与 `BUILD_TIMESTAMP`
- `WEB_ROOT` 编译期默认指向本仓库 `web/`，运行时可用环境变量覆盖

验证产物：

```bash
ls -l bin/web_server
```

## 部署到 192.168.8.137

### 1. 同步仓库

```bash
# 在开发机执行（web/ 约 50MB，其中 model 约 46MB）
rsync -av --delete \
  --exclude build/ --exclude bin/ --exclude '*.log' \
  /home/jinjiao/jxg-web-server/ jinjiao@192.168.8.137:/home/jinjiao/jxg-web-server/

# 或 scp 整目录
scp -r /home/jinjiao/jxg-web-server jinjiao@192.168.8.137:/home/jinjiao/
```

### 2. 编译

```bash
ssh jinjiao@192.168.8.137
cd /home/jinjiao/jxg-web-server
source /opt/ros/lyrical/setup.bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1
```

### 3. 安装并启动服务

```bash
sudo bash scripts/install_web_service.sh
```

脚本会写入 `/etc/systemd/system/jxg-web.service`、`daemon-reload`、`enable --now`，
并打印服务状态和环境变量修改方法。服务以 root 运行（WebSSH / WebFTP 需要），
`Restart=always`，`WorkingDirectory` 为本仓库。
若 137 上已有旧的 `jxg-web.service`，脚本会先停止它；端口冲突时修改
`scripts/web_env.conf` 中的 `JXG_WEB_PORT`。

### 4. 自检

```bash
curl -s http://127.0.0.1:8088/api/version
# {"ok":true,"proc":"web_server","version":"4.0.0","build":"YYYYMMDD-HHMM",
#  "built":"YYYY-MM-DD HH:MM:SS UTC","cwd":"/home/jinjiao/jxg-web-server"}
journalctl -u jxg-web -n 50
```

## 环境变量

配置写在 `scripts/web_env.conf`（`start_web.sh` 自动加载，unit 也以
`EnvironmentFile=-` 引入）：

| 变量 | 默认 | 说明 |
| --- | --- | --- |
| `JXG_WEB_PORT` | `8088` | HTTP / WebSocket 监听端口（`0.0.0.0`） |
| `WEB_ADMIN_TOKEN` | 空（局域网放行） | 非空时 WebSSH / WebFTP / 电源等管理操作需 `?token=` 或 `X-Admin-Token` |
| `JXG_BRIDGE_HOST` | `127.0.0.1` | 管控平台 TCP 地址 |
| `JXG_BRIDGE_PORT` | `9000` | 管控平台 TCP 端口 |
| `JXG_BRIDGE_SN` | `JXG` | 平台注册序列号 |
| `JXG_BRIDGE_ENABLE` | 启用 | `0` 关闭平台 TCP 桥（仅保留 Web / ROS 功能） |
| `WEB_ROOT` | `<仓库>/web` | 静态页根目录（启动脚本固定设置） |
| `ROS_DISTRO` | `lyrical` | 启动脚本 source `/opt/ros/<distro>/setup.bash`，未设置时取 `/opt/ros` 下第一个可用发行版 |

修改后重启生效：

```bash
sudo systemctl restart jxg-web
```

`start_web.sh` 在 `fastdds_udp_only.xml` 存在时会导出
`FASTDDS_DEFAULT_PROFILES_FILE` / `FASTRTPS_DEFAULT_PROFILES_FILE`，
避免 root 进程与普通用户 CLI 的 SHM 段不互通。

## 与主程序的关系

本服务只负责 Web / WS / 管控平台桥，不驱动机器人。ROS2 话题桥依赖同机运行的
`rl_real_JXG`（同一 ROS domain，话题前缀 `/rl_real/*`）。两者独立 systemd 单元，
重启主程序不会中断浏览器会话、WebSSH 与日志流。

## 接口速查

- `GET /`、`/console.html`、`/mobile.html`、`/login.html` 等静态页
- `GET /api/version` → `{"ok":true,"proc","version","build","built","cwd"}`
- `GET /ws` → WebSocket 遥测 / 命令（浏览器控制台）
- `GET /api/fs/?op=...` → 文件管理（WebFTP）
- 管控平台 TCP：一行一条 JSON，上行 `hello` / `telemetry` / `ack` / `result` / `pong` / ops，
  下行 `ping` / `command` / `ops`


### Chassis input selector

The integrated chassis card switches between manual and navigation input through
`GET/POST /api/chassis/mode` (POST JSON: `{"mode":"manual"}` or
`{"mode":"navigation"}`). Existing Web authentication and same-origin write
checks apply. A switch aborts the current mission, neutralizes PWM, restarts the
bridge, and confirms the new input topic with a DISARMED heartbeat. It never
starts a mission or arms manual control.

On the KICKPI deployment, install `scripts/chassis_mode.py` root-owned as
`/usr/local/lib/jxg/chassis_mode.py` (0755) and install the narrowly scoped
`deploy/chassis-mode.sudoers` in `/etc/sudoers.d/jxg-chassis-mode` (0440),
then validate with `visudo -cf /etc/sudoers.d/jxg-chassis-mode`.
The helper supports only the two fixed input modes and the known driver service.


### JT16 SLAM service controls

The SLAM tab uses GET/POST /api/slam/control (POST JSON action: start, stop,
or restart). It manages jxg-jt16-slam.service, independently of the raw lidar.
Navigation is managed by jxg-jt16-navigation.service; a SLAM start/restart
resets navigation and its coordinate session after aborting the current mission
and disabling PWM. The UI finishes and saves an active recording before stop
or restart. A direct control request is refused while a recording is active.

Install scripts/slam_control.py root-owned as /usr/local/lib/jxg/slam_control.py
(0755), deploy/slam-control.sudoers as /etc/sudoers.d/jxg-slam-control (0440),
and the two deploy/jxg-jt16-{slam,navigation}.service units in /etc/systemd/system.
Install deploy/jxg-jt16-components.conf as the stack's 60-components.conf drop-in.
The deploy/jt16 folder records the matching board launch and health scripts.
After daemon-reload, restart jxg-jt16-stack.service. Its dependency units start
at boot; stopping SLAM manually leaves raw lidar running and is respected by
the health monitor. A restart creates a new navigation coordinate session.


### JT16 避障参数页
避障页提供53项导航与感知参数，使用 scripts/jt16_avoidance_config.py 的统一契约。
保存文件为 ~/.config/robodog/jt16_navigation.json，与旧机器狗配置分开。
保存不会改变当前运行值；“应用已保存参数”先结束任务并解除底盘使能，再重启
jxg-jt16-navigation.service，SLAM与地图录制保持运行。应用会重建导航原点；已保存航点按当前导航坐标直接使用，不要求重新确认。
运行栏展示当前服务启动快照，并核对服务 InvocationID 和两个导航、一个感知进程。
部署时同步 scripts/slam_control.py 至 /usr/local/lib/jxg/slam_control.py，
同步 deploy/jt16/navigation_preview.launch.py 至 ~/jt16_ws/，编译并部署两个导航/感知可执行文件。


### JT16 平面高度约束
当前平面底盘的 Point-LIO 启用 mapping.fixed_lidar_height_enabled，
mapping.fixed_lidar_height_m=0.5。雷达与IMU外参平移为零，因此滤波状态Z=0.5m、
垂直速度=0；每次预测及雷达/IMU更新后同时投影状态与Z协方差。
里程计、TF、点云和内部地图使用同一约束，不依靠网页隐藏高度。
源码补丁为 deploy/jt16/pointlio_fixed_height.patch，应用到 ~/ros2_ws/src/Point-LIO 后重新编译。
当前避障按车体高度计算，地面基准0m，障碍范围0.1～0.9m，即雷达平面上下各0.4m。
