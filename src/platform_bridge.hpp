// ============================================================================
// platform_bridge —— 机器人管控平台 TCP 桥客户端(由 ros_bridge_client.py 合并而来)
//
// 与平台 robotctl.bridge 的协议(一行一条 JSON):
//   上行: hello / telemetry / ack / result / event / pong
//   下行: welcome / registered / command / ping
//
// 设计:纯网络线程,不碰 ROS 类型;速度与命令通过回调交回 web_server 发布到
//       /rl_real/web_cmd_vel 与 /rl_real/command。遥测缓存由 ROS 订阅回调写入。
// ============================================================================
#ifndef PLATFORM_BRIDGE_HPP
#define PLATFORM_BRIDGE_HPP

#include <functional>
#include <string>
#include <vector>

namespace platform_bridge
{
struct Config
{
    std::string host = "127.0.0.1";     // 环境变量 JXG_BRIDGE_HOST
    int         port = 0;               // JXG_BRIDGE_PORT（0=未配置，不再回退 9000）
    std::string sn   = "JXG";           // JXG_BRIDGE_SN
    std::string name = "四足机器人 JXG";  // JXG_BRIDGE_NAME
    std::string model = "quadruped";    // JXG_BRIDGE_MODEL
    std::string version = "v8.0";       // JXG_BRIDGE_VERSION
    // 大脑板雷达馈送(24 线距离, TCP 行 JSON)。host 为空表示关闭。
    std::string lidar_host = "192.168.8.137";  // JXG_LIDAR_HOST
    int         lidar_port = 9100;             // JXG_LIDAR_PORT
    // ---- 双板互备: 直连平台失败时经对端板局域网中继转发 ----
    std::string peer;                   // JXG_BRIDGE_PEER, 如 192.168.8.236:19101（空=禁用）
    int         relay_port = 19101;     // JXG_BRIDGE_RELAY_PORT, 本板监听供对端使用
    bool        relay_enabled = true;   // JXG_BRIDGE_RELAY=0 可关闭
};

using VelFn     = std::function<void(double vx, double wz)>;
using CommandFn = std::function<void(const std::string &name)>;

/// 启动后台桥客户端线程(断线 3s 自动重连;连不上只打印日志,不影响 web_server)。
/// 重复调用安全(已在运行则忽略)。
void Start(const Config &cfg, VelFn vel, CommandFn command);
/// 停止并回收线程
void Stop();

/// 当前生效配置(线程安全快照;Stop 后仍保留上次值)
Config CurrentConfig();
/// TCP 是否已连接平台
bool Connected();

/// 平台经桥推送的交底脚本（id -> 脚本 JSON），web_server 播报时优先使用
std::string BriefingScript(int id);

/// 播报进度上行（桥已连接时优先使用，不再回连平台 HTTP）
void SendBriefingProgress(int id, const std::string &key, const std::string &state);

/// 平台配对下发的设备令牌(registered/token_rotate 落盘);空表示未配对
std::string PlatformToken();
/// 优先使用平台下发的设备令牌;未配对时回退消息里携带的旧全局令牌
std::string PlatformTokenOr(const std::string &fallback);
/// 平台 HTTP 文件面地址(如 http://192.168.8.127:8080),由 registered 下发
std::string PlatformHttpUrl();

// ---- 平台参数 / 双板中继 ----
/// 设备配置落盘路径(web_server 启动时注入)
void SetDeviceCfgPath(const std::string &path);
/// 桥接未启动时也写入内部配置快照(平台参数页在“未启用”状态下也能修改并启动)
void PrimeConfig(const Config &cfg);
/// 平台参数 + 中继状态快照(JSON)
std::string PlatformCfgJson();
/// 修改并持久化平台地址/端口;成功后热重连。失败返回 false 并写 error
bool SetPlatformTarget(const std::string &host, int port, std::string *error);
/// 中继状态(JSON)
std::string RelayStateJson();
/// 最近的平台连接日志(JSON: {"ok":true,"lines":[{ts,time,text}]})
std::string ConnectionLogsJson(int limit);
/// 手动切换链路模式: auto / direct / relay
bool SetRelayMode(const std::string &mode, std::string *error);

// ---- 控制权仲裁(方案B 软互斥) ----
/// 平台是否正在遥控(最近 800ms 内收到过 teleop 速度帧)。
/// 为 true 时 web 侧速度帧应让位, 避免两路手柄同时注入同一话题互相覆盖。
bool RemoteControlActive();
/// 平台是否已急停闩锁(web 必须同步感知, 否则会静默解除云端急停)
bool RemoteEstopLatched();
/// 注册控制权变化回调(platform_active 变化时触发, 用于向浏览器广播)
void SetControlChangeFn(std::function<void(bool platform_active)> fn);

// ---- v2.4 协议对齐新增能力 ----

/// ROS 订阅流: 起 `ros2 topic echo` 常驻子进程，逐条文本以 ros_msg 帧上行。
/// 同一 sub_id 重复调用时先停旧的。topic 必须是合法 ROS 名。
bool RosSubStart(const std::string &sub_id, const std::string &topic,
                 const std::string &type, std::string *error);
/// 停止指定 sub_id 的订阅流(不存在时静默成功)。
void RosSubStop(const std::string &sub_id);
/// 进程退出/断线时停掉全部订阅流。
void RosSubStopAll();

/// 当前播放音量 JSON: {"percent":0-100,"mute":bool,"control":"PCM"}
std::string AudioVolumeJson();
/// 设置音量。percent 为空=不改，mute 为 "1"/"0" 或 "true"/"false"，为空=不改。
bool SetAudioVolume(const std::string &percent, const std::string &mute,
                    std::string *error);

/// 任务取消播报(v2.4 voice_cancel)：立刻静音，再本地合成「平台任务已取消」。
void VoiceCancelAnnounce();

/// 同步视频预设路数(v2.4 preset_sync)。streams_raw 是 JSON 数组文本。
/// 返回成功解析的通道数。设备据此开关 WHIP 推流管道。
bool ApplyVideoPresets(const std::string &streams_raw, int *applied,
                       std::string *error);

// ---- 遥测缓存(ROS 订阅回调调用,线程安全) ----
/// /rl_real/pose2d 原始 float[7]: x,y,z,yaw,vel_x,vel_y,yaw_rate
void UpdatePose(const std::vector<float> &data);
/// 履带车专用: 位置取自导航系 /lidar_data(与平台 nav_origin 语义一致),
/// 速度取自 Point-LIO 里程计 twist。避免 /aft_mapped_to_init 里
/// "位置=world 系、四元数 yaw=导航系" 的混搭直接上云。
void UpdateNavPose(double x, double y, double z, double yaw);
/// 只更新速度分量(来自里程计 twist), 不改位置/朝向
void UpdateVelocity(double vx, double vy, double yaw_rate);
/// /rl_real/imu_state 原始 float[19]: quat_wxyz,rpy,acc,gyro,pos_ned,vel_body
void UpdateImu(const std::vector<float> &data);
void UpdatePosture(const std::string &json);   // /rl_real/posture 原始 JSON
/// /rl_real/feedback 指令应答文本(保留最近若干条,随遥测下发)
void UpdateFeedback(const std::string &text);
/// 卧姿校验发布回调(/rl_real/check_stand),由 web_server 注入进程内发布器,
/// 避免每次校验都起一个 ros2 topic pub 进程(7-10s)
void SetCheckStandFn(std::function<void()> fn);
/// /rl_real/motor_state 原始 float 数组(9/10/11 字段一块,自适应)
void UpdateMotorState(const std::vector<float> &data);
/// /rl_real/foot_force 原始 float[13]
void UpdateFootForce(const std::vector<float> &data);
}  // namespace platform_bridge

#endif  // PLATFORM_BRIDGE_HPP
