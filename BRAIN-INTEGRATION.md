# 大脑统一站点融合部署（2026-10-31）

## 实际状态
- 统一站点：`http://192.168.8.137:8088/`，目录 `~/jxg-web-server`。
- 原大脑 `jxg-web.service` / `~/web` / 8080 保留，提供脑部生命周期、地图、相机、任务等内部兼容接口。8088 后端经回环代理，仍执行统一站点登录鉴权。
- 小脑 192.168.8.236 的服务未修改。小脑专属管理功能按用户要求暂缓迁移，新站对应功能明确拒绝，不会错误访问大脑的串口、蓝牙、运控模型和服务。
- 统一站点暂为独立进程，尚未安装开机自启。`sudo -n true` 失败（需要密码），未绕过权限。

## 页面
左侧下拉：3D仿真、相机、雷达点云、避障图、地图管理。
右侧新增「大脑」分组：作业监护、任务状态、任务管理、避障、调试、话题调试、传感器数据。
脑模块在 `web/brain/` 隔离，避免两份 main、DOM ID、原生 /ws 与 rosbridge 协议相互冲突。脑 ROS 地址由当前 hostname 推导至9090。

## 已验证
- 在大脑现有 micromamba ROS 环境编译 C++ 后端成功；无需新增 /opt/ros。
- 编译曾失败于 lttng 库路径，补 conda lib 链接路径后通过。
- 回环模拟代理测试：鉴权、query、2MiB响应、1.1MiB上传哈希、DELETE、503未迁移模型、502上游断线均通过。
- Chrome实际板端访问：桌面、移动无pageerror，脑页签/左视图切换通过；无自动HTTP写请求。
- 8088的 debug/state、maps、camera/state、camera/ir/state、helmet/state 返回HTTP200。
- 传感器实时数据已显示。相机曾报告自动重连/帧过期，后自动恢复；最终新旧入口均 frame_available=true、帧龄约0.08秒，真实浏览器彩色图像 naturalWidth=725、naturalHeight=1280，画面可见。未为此重启相机。
- SLAM/dog启动、机器人运动、写运控参数、真实重启未测试。

## 暂缓/限制
- 不迁移小脑串口遥控、BMS执行、主控模型、WebSSH/FTP、运控服务管理、平台设备身份；原小脑入口仍在。
- 大脑旧电机IndexedDB录制/回放UI未迁入；移动控制、电机看板、仿真复用统一站点已有能力。
- 旧大脑8080仍对LAN开放，尚未进行正式端口收敛；ROS自启仍调用该接口，不能直接停它。
- 新站尚未安装systemd；独立进程不保证重启恢复。

## 安装独立自启（需要sudo）
先检查服务文件：`deploy/jxg-unified-web.service`，再运行：

```bash
sudo bash /home/jinjiao/jxg-web-server/scripts/install_unified_brain_service.sh
```

仅安装新单元 `jxg-unified-web.service`，不会覆盖旧 `jxg-web`。安装器验证本次手工进程归属后停止它，再由systemd接管8088。服务以jinjiao运行，不需要root访问硬件。

## 回退
未覆盖原大脑站点或小脑站点。使用8080恢复原脑站，使用小脑8088恢复原小脑站。如已安装新单元，仅停 `jxg-unified-web`；不要停 `jxg-web`、`jxg-lidar`、`jxg-camera`、运控或ROS。
本机完整原始备份：`C:/Users/22716/jxg-unified-web-migration/20261031-122901/{brain-web.tar.gz,cerebellum-unified.tar.gz}`，含当时未提交工作区。没有创建提交或推送。
