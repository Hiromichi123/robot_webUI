// ============================================================================
// platform_bridge —— 机器人管控平台 TCP 桥客户端(合并自 ros_bridge_client.py)
//
// 线程模型:单后台线程「连接 -> 收行 -> 5Hz 遥测 -> 航点控制」;
//           所有写 socket 都发生在该线程内,socket 无需加锁。
// 遥测数据来自 ROS 订阅回调写入的缓存(UpdatePose/UpdateImu/UpdatePosture)
// 与 bms_ble::GetSnapshot();速度/命令通过回调交回 web_server 发布 ROS 话题。
// ============================================================================
#include "platform_bridge.hpp"
#include "paths.hpp"

#include "bms_ble.hpp"
#include "board_ops.hpp"
#include "brain_proxy.hpp"
#include "whip_stream.hpp"
#include "voice_bridge.hpp"

// web_server_main.cpp 提供:执行一条 rc 子命令并返回当前状态快照
// (回到 {"ok","action","msg","info","list"}),供平台 ops 同步取用
std::string RcOpsJson(const std::string &text);

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <signal.h>
#include <csignal>
#include <ctime>
#include <deque>
#include <mutex>
#include <map>
#include <memory>
#include <string>
#include <sstream>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <fstream>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

namespace platform_bridge
{
namespace
{
using Clock = std::chrono::steady_clock;

// ---------------------------------------------------------------- 遥测缓存
std::mutex  g_mu;
double      g_x = 0.0, g_y = 0.0, g_yaw = 0.0, g_vx = 0.0, g_vy = 0.0;
double      g_roll = 0.0, g_pitch = 0.0;
std::string g_posture;
// 完整 IMU / 里程计原始帧(仪表盘展示全量数据;超过 1s 未更新不再上报)
// 固定长度缓冲: 高频回调(数百 Hz)下避免每帧堆分配/整包拷贝
constexpr size_t    kImuCap = 24;   // 实际 19 项
constexpr size_t    kPoseCap = 8;   // 实际 7 项
std::array<float, kImuCap> g_imu{};
size_t              g_imu_n = 0;
Clock::time_point   g_imu_at{};
std::array<float, kPoseCap> g_pose{};
size_t              g_pose_n = 0;
Clock::time_point   g_pose_at{};

std::atomic<bool> g_run{false};
std::thread       g_thread;

// 当前生效配置与连接状态(供 Web 关于页展示/编辑后热重启)
std::mutex        g_cfg_mu;
Config            g_cfg;
std::atomic<bool> g_connected{false};

// ---- 双板中继 ----
std::atomic<int>  g_link_mode{0};            // 0 自动 1 只直连 2 只走中继
std::atomic<bool> g_via_relay{false};
std::atomic<bool> g_relay_run{false};
std::atomic<bool> g_relay_listen_ok{false};
std::atomic<int>  g_relay_port{19101};
std::atomic<bool> g_force_reconnect{false};
std::mutex        g_relay_mu;
std::string       g_peer;
std::string       g_devcfg_path;
std::thread       g_relay_thread;

// ---- 平台 teleop 自动上膛: 履带底盘控制器默认 DISARMED, 未 enable 时速度帧会被
//      静默丢弃。平台下发 teleop 时按需补发 enable, 并在 watchdog(0.5s)掉膛后重上。
std::mutex        g_arm_mu;
std::chrono::steady_clock::time_point g_arm_sent{};
bool              g_arm_known = false;
// 急停闩锁: estop 后置 true, 屏蔽 teleop 的自动上膛, 防止下一帧速度把车重新唤醒。
// 只有 resume 显式解除。这是安全联锁, 不可被 teleop 自动清除。
bool              g_estop_latched = false;

// ---- 控制权仲裁(方案B): 平台 teleop 活跃判定 ----
std::atomic<int64_t> g_remote_last_teleop_ms{0};   // 最近一次 teleop 的 steady_clock 毫秒
std::atomic<bool>    g_remote_active{false};       // 平台是否正在遥控
std::atomic<bool>    g_remote_estop{false};        // 平台急停闩锁(供 web 同步)
std::function<void(bool)> g_control_change_fn;     // 控制权变化回调
std::mutex           g_cc_mu;

void Log(const std::string &msg);   // 前置声明(定义在后面, RefreshRemoteActive 需先用到)

inline int64_t NowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               Clock::now().time_since_epoch()).count();
}

// 协议 v2.3 的 hello/telemetry 需要设备时间戳(秒)
double EpochSeconds()
{
    using namespace std::chrono;
    return duration_cast<duration<double>>(system_clock::now().time_since_epoch()).count();
}

// 刷新控制权: 800ms 内有 teleop 视为平台在控
void RefreshRemoteActive()
{
    const bool active = (NowMs() - g_remote_last_teleop_ms.load()) <= 800;
    if (active != g_remote_active.load())
    {
        g_remote_active.store(active);
        std::function<void(bool)> cb;
        { std::lock_guard<std::mutex> lk(g_cc_mu); cb = g_control_change_fn; }
        if (cb) cb(active);
        Log(active ? "控制权: 平台接管遥控" : "控制权: 平台释放遥控");
    }
}


// ---- 平台连接日志(环形缓冲,供 Web 平台管理页查看) ----
std::mutex g_connlog_mu;
std::deque<std::pair<long long, std::string>> g_connlog;

// -------------------------------------------------------------- 雷达馈送缓存
// 大脑板 lidar_feed 以 10Hz 推 {"alive":true,"rays":[24 个距离]};平台遥测
// extra.lidar 直接用它绘制 2D 扫描。数据超过 1s 未更新则不再上报。
std::mutex          g_lidar_mu;
std::vector<double> g_lidar_rays;
Clock::time_point   g_lidar_at{};
std::thread         g_lidar_thread;

// -------------------------------------------------------------- 电机/足端力缓存
// /rl_real/motor_state(每电机 9/10/11 float)与 /rl_real/foot_force(float[13])
// 由 ROS 订阅回调写入;遥测帧里超过 1s 未更新的数据不再上报。
constexpr size_t    kMotorCap = 16 * 12;  // 16 台 × 最长 12 列, 留余量
constexpr size_t    kFootCap = 16;        // 实际 13 项
std::mutex          g_act_mu;
std::array<float, kMotorCap> g_motors{};
size_t              g_motors_n = 0;
Clock::time_point   g_motors_at{};
std::array<float, kFootCap> g_foot{};
size_t              g_foot_n = 0;
Clock::time_point   g_foot_at{};

// ------------------------------------------------------------------ 日志
void Log(const std::string &msg)
{
    std::printf("[platform] %s\n", msg.c_str());
    std::fflush(stdout);
}

// ---------------------------------------------------------------- 连接日志
void ConnLog(const std::string &text)
{
    {
        std::lock_guard<std::mutex> lk(g_connlog_mu);
        g_connlog.emplace_back(static_cast<long long>(std::time(nullptr)), text);
        while (g_connlog.size() > 300) g_connlog.pop_front();
    }
    Log(text);
}

// ---------------------------------------------------------------- JSON 工具
std::string JsonEscape(const std::string &s)
{
    std::string out;
    out.reserve(s.size() + 8);
    for (const char ch : s)
    {
        const unsigned char c = static_cast<unsigned char>(ch);
        switch (c)
        {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n";  break;
            case '\r': out += "\\r";  break;
            case '\t': out += "\\t";  break;
            default:
                if (c < 0x20)
                {
                    char b[8];
                    std::snprintf(b, sizeof b, "\\u%04x", c);
                    out += b;
                }
                else
                {
                    out += ch;
                }
        }
    }
    return out;
}

// 数字格式化:非有限值一律回落 0,避免产出非法 JSON(NaN/Infinity)
std::string Num(double v)
{
    if (!std::isfinite(v)) v = 0.0;
    char b[32];
    std::snprintf(b, sizeof b, "%.6g", v);
    return b;
}

std::string JsonUnescape(const std::string &s)
{
    std::string out;
    out.reserve(s.size());
    for (size_t i = 0; i < s.size(); ++i)
    {
        if (s[i] != '\\') { out += s[i]; continue; }
        if (++i >= s.size()) break;
        switch (s[i])
        {
            case 'n': out += '\n'; break;
            case 't': out += '\t'; break;
            case 'r': out += '\r'; break;
            case 'b': out += '\b'; break;
            case 'f': out += '\f'; break;
            case 'u':  // 协议内字段均为 ASCII;跳过 4 位十六进制,不做码位映射
                i = (i + 4 < s.size()) ? i + 4 : s.size() - 1;
                break;
            default: out += s[i];
        }
    }
    return out;
}

// 取顶层 key 的原始值切片(跳过字符串内容,支持嵌套对象/数组;不做完整解析)
bool JsonFindRaw(const std::string &json, const std::string &key, std::string &raw)
{
    int depth = 0;
    for (size_t i = 0; i < json.size(); ++i)
    {
        const char ch = json[i];
        if (ch == '"')
        {
            size_t j = i + 1;
            bool esc = false;
            for (; j < json.size(); ++j)
            {
                if (esc) { esc = false; continue; }
                if (json[j] == '\\') { esc = true; continue; }
                if (json[j] == '"') break;
            }
            if (j >= json.size()) return false;
            std::string lit = json.substr(i + 1, j - i - 1);
            size_t k = j + 1;
            while (k < json.size() && std::isspace(static_cast<unsigned char>(json[k]))) ++k;
            if (depth == 1 && lit == key && k < json.size() && json[k] == ':')
            {
                size_t v = k + 1;
                while (v < json.size() && std::isspace(static_cast<unsigned char>(json[v]))) ++v;
                size_t e = v;
                int    d = 0;
                bool   in_str = false, esc2 = false;
                for (; e < json.size(); ++e)
                {
                    const char c = json[e];
                    if (in_str)
                    {
                        if (esc2) esc2 = false;
                        else if (c == '\\') esc2 = true;
                        else if (c == '"') in_str = false;
                        continue;
                    }
                    if (c == '"') { in_str = true; continue; }
                    if (c == '{' || c == '[') { ++d; continue; }
                    if (c == '}' || c == ']')
                    {
                        if (d == 0) break;
                        --d;
                        continue;
                    }
                    if (c == ',' && d == 0) break;
                }
                raw = json.substr(v, e - v);
                while (!raw.empty() && std::isspace(static_cast<unsigned char>(raw.back()))) raw.pop_back();
                return true;
            }
            i = j;  // 跳过整个字符串字面量
            continue;
        }
        if (ch == '{' || ch == '[') ++depth;
        else if (ch == '}' || ch == ']') --depth;
    }
    return false;
}

bool JsonGetStr(const std::string &json, const std::string &key, std::string &out)
{
    std::string raw;
    if (!JsonFindRaw(json, key, raw) || raw.size() < 2 || raw.front() != '"') return false;
    out = JsonUnescape(raw.substr(1, raw.size() - 2));
    return true;
}

bool JsonGetNum(const std::string &json, const std::string &key, double &out)
{
    std::string raw;
    if (!JsonFindRaw(json, key, raw) || raw.empty()) return false;
    if (raw.front() == '"') raw = raw.substr(1, raw.size() - 2);
    char *end = nullptr;
    const double v = std::strtod(raw.c_str(), &end);
    if (end == raw.c_str()) return false;
    out = v;
    return true;
}

bool JsonGetBool(const std::string &json, const std::string &key, bool &out)
{
    std::string raw;
    if (!JsonFindRaw(json, key, raw)) return false;
    if (raw == "true") { out = true; return true; }
    if (raw == "false") { out = false; return true; }
    return false;
}

// cmd_id 既可能是字符串也可能是数字,统一取文本形式
std::string JsonIdText(const std::string &json, const std::string &key)
{
    std::string raw;
    if (!JsonFindRaw(json, key, raw) || raw.empty() || raw == "null") return std::string();
    if (raw.front() == '"' && raw.size() >= 2) return JsonUnescape(raw.substr(1, raw.size() - 2));
    return raw;
}

// ------------------------------------------------------------------ socket
// 带 3s 超时的非阻塞 connect(支持域名),失败返回 -1
int Connect(const Config &cfg)
{
    addrinfo hints{};
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo *res = nullptr;
    const std::string port = std::to_string(cfg.port);
    if (::getaddrinfo(cfg.host.c_str(), port.c_str(), &hints, &res) != 0) return -1;

    int fd = -1;
    for (addrinfo *it = res; it != nullptr; it = it->ai_next)
    {
        fd = ::socket(it->ai_family, it->ai_socktype, it->ai_protocol);
        if (fd < 0) continue;
        const int fl = ::fcntl(fd, F_GETFL, 0);
        ::fcntl(fd, F_SETFL, fl | O_NONBLOCK);
        const int rc = ::connect(fd, it->ai_addr, it->ai_addrlen);
        if (rc == 0) break;
        if (errno == EINPROGRESS)
        {
            pollfd p{fd, POLLOUT, 0};
            if (::poll(&p, 1, 3000) == 1 && !(p.revents & (POLLERR | POLLHUP)))
            {
                int err = 0;
                socklen_t len = sizeof err;
                if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0) break;
            }
        }
        ::close(fd);
        fd = -1;
    }
    ::freeaddrinfo(res);
    if (fd >= 0)
    {
        const int one = 1;
        ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    }
    return fd;
}

// 行写入(非阻塞下循环 send;绝对时限兜底:小帧 10s,大帧(>64KiB,如地图
// PCD base64)跨网慢链路给足 300s,须覆盖平台侧 PCD_TIMEOUT=240s;超时/断开返回 false)
bool SendLine(int fd, const std::string &line)
{
    std::string data = line;
    data += '\n';
    const auto deadline = Clock::now() +
        ((data.size() > 64 * 1024) ? std::chrono::seconds(300) : std::chrono::seconds(10));
    size_t off = 0;
    while (off < data.size())
    {
        const ssize_t n = ::send(fd, data.data() + off, data.size() - off, MSG_NOSIGNAL);
        if (n > 0) { off += static_cast<size_t>(n); continue; }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            const auto remain = std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - Clock::now()).count();
            if (remain <= 0) return false;
            pollfd p{fd, POLLOUT, 0};
            const int wait = static_cast<int>(std::min<long long>(remain, 1000));
            ::poll(&p, 1, wait);
            if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) return false;
            continue;  // 可写或 poll 超时但未到 deadline,回去重试 send
        }
        return false;
    }
    return true;
}

// ops 线程与遥测线程共用同一 fd,所有写 socket 必须走这里串行化
std::mutex g_send_mu;
// 当前平台连接 fd(-1 表示未连接):供播报进度等旁路线程上行
std::atomic<int> g_send_fd{-1};

bool SendLineLocked(int fd, const std::string &line)
{
    std::lock_guard<std::mutex> lk(g_send_mu);
    return SendLine(fd, line);
}

// 可被 Stop() 打断的休眠;返回 false 表示已请求停止
bool WaitRun(int ms)
{
    for (int i = 0; i < ms / 100; ++i)
    {
        if (!g_run.load()) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return g_run.load();
}

// ------------------------------------------------------------ 雷达馈送客户端
// 解析大脑板一行 JSON: {"ts":..,"alive":bool,"n":24,"rays":[...]}
bool ParseLidarLine(const std::string &line, std::vector<double> *rays, bool *alive)
{
    const size_t key = line.find("\"rays\"");
    if (key == std::string::npos) return false;
    bool a = true;
    JsonGetBool(line, "alive", a);
    const size_t p0 = line.find('[', key);
    if (p0 == std::string::npos) return false;
    std::vector<double> v;
    size_t p = p0 + 1;
    while (p < line.size() && v.size() < 128)
    {
        while (p < line.size() && (line[p] == ' ' || line[p] == ',')) ++p;
        if (p >= line.size() || line[p] == ']') break;
        const char *s = line.c_str() + p;
        char *end = nullptr;
        const double d = std::strtod(s, &end);
        if (end == s) return false;
        p = static_cast<size_t>(end - line.c_str());
        v.push_back(d);
    }
    if (v.size() < 4) return false;
    *rays = std::move(v);
    *alive = a;
    return true;
}

// 与大脑板 lidar_feed 的长连接:收帧更新缓存,5s 无数据或断开则 2s 后重连
void LidarLoop(const Config &cfg)
{
    while (g_run.load())
    {
        if (cfg.lidar_host.empty()) return;
        Config c;
        c.host = cfg.lidar_host;
        c.port = cfg.lidar_port;
        const int fd = Connect(c);
        if (fd < 0)
        {
            Log("雷达馈送连接失败 " + c.host + ":" + std::to_string(c.port) + ",2s 后重试");
            if (!WaitRun(2000)) return;
            continue;
        }
        Log("雷达馈送已连接 " + c.host + ":" + std::to_string(c.port));
        std::string buf;
        auto last = Clock::now();
        while (g_run.load())
        {
            pollfd p{fd, POLLIN, 0};
            if (::poll(&p, 1, 200) > 0)
            {
                if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
                if (p.revents & POLLIN)
                {
                    char tmp[8192];
                    const ssize_t n = ::recv(fd, tmp, sizeof tmp, 0);
                    if (n > 0) buf.append(tmp, static_cast<size_t>(n));
                    else if (n == 0) break;
                    else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) break;
                }
            }
            size_t pos = 0;
            while ((pos = buf.find('\n')) != std::string::npos)
            {
                const std::string line = buf.substr(0, pos);
                buf.erase(0, pos + 1);
                std::vector<double> rays;
                bool alive = true;
                if (!ParseLidarLine(line, &rays, &alive)) continue;
                std::lock_guard<std::mutex> lk(g_lidar_mu);
                if (alive) { g_lidar_rays = std::move(rays); g_lidar_at = Clock::now(); }
                else       { g_lidar_at = Clock::time_point{}; }
                last = Clock::now();
            }
            if (buf.size() > 65536) break;
            if (Clock::now() - last > std::chrono::seconds(5)) break;  // 长时间无帧
        }
        ::close(fd);
        {
            std::lock_guard<std::mutex> lk(g_lidar_mu);
            g_lidar_at = Clock::time_point{};
        }
        if (g_run.load())
        {
            Log("雷达馈送断开,2s 后重连");
            WaitRun(2000);
        }
    }
}

// ---------------------------------------------------------------- 遥测帧
std::string StateName(const std::string &fsm, double speed)
{
    if (fsm.find("Locomotion") != std::string::npos)
        return speed > 0.05 ? "navigating" : "idle";
    if (fsm.find("GetUp") != std::string::npos) return "standing";
    if (fsm.find("GetDown") != std::string::npos || fsm.find("Passive") != std::string::npos)
        return "lying";
    return "idle";
}

std::string TelemetryFrame()
{
    double x = 0.0, y = 0.0, yaw = 0.0, vx = 0.0, vy = 0.0, roll = 0.0, pitch = 0.0;
    std::string posture;
    std::vector<float> imu, pose;
    Clock::time_point imu_at, pose_at;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        x = g_x; y = g_y; yaw = g_yaw; vx = g_vx; vy = g_vy;
        roll = g_roll; pitch = g_pitch;
        posture = g_posture;
        if (g_imu_n) imu.assign(g_imu.begin(), g_imu.begin() + g_imu_n);
        imu_at = g_imu_at;
        if (g_pose_n) pose.assign(g_pose.begin(), g_pose.begin() + g_pose_n);
        pose_at = g_pose_at;
    }

    const bms_ble::Snapshot bms = bms_ble::GetSnapshot();
    const double speed = std::hypot(vx, vy);

    std::string fsm, posture_name;
    bool motors_ready = false;
    JsonGetStr(posture, "fsm", fsm);
    JsonGetStr(posture, "posture", posture_name);
    JsonGetBool(posture, "motors_ready", motors_ready);

    // 协议 v2.3：agv 的状态枚举是 idle/moving/navigating/docking/docked。
    // 履带车没有 /rl_real/posture（无发布者），按速度与急停闩锁判定即可；
    // 其余机型保留四足原有的 FSM 映射。
    std::string model;
    { std::lock_guard<std::mutex> lk(g_cfg_mu); model = g_cfg.model; }
    bool estop = false;
    { std::lock_guard<std::mutex> lk(g_arm_mu); estop = g_estop_latched; }
    const std::string state = estop ? "estop"
        : (model == "agv" ? (speed > 0.05 ? "moving" : "idle")
                          : StateName(fsm, speed));

    std::string f;
    f.reserve(1600);
    f += "{\"type\":\"telemetry\"";
    f += ",\"battery\":" + Num(bms.soc < 0 ? 0.0 : static_cast<double>(bms.soc));
    f += ",\"x\":" + Num(x);
    f += ",\"y\":" + Num(y);
    f += ",\"yaw\":" + Num(yaw);
    f += ",\"speed\":" + Num(speed);
    f += ",\"state\":\"" + state + "\"";
    f += ",\"ts\":" + Num(EpochSeconds());
    f += ",\"extra\":{\"voltage\":" + Num(bms.voltage);
    f += ",\"current\":" + Num(bms.current);
    f += ",\"roll\":" + Num(roll);
    f += ",\"pitch\":" + Num(pitch);
    f += ",\"posture\":";
    f += posture_name.empty() ? "null" : "\"" + JsonEscape(posture_name) + "\"";
    f += ",\"fsm\":";
    f += fsm.empty() ? "null" : "\"" + JsonEscape(fsm) + "\"";
    f += ",\"motors_ready\":";
    f += motors_ready ? "true" : "false";
    // 平台控制页/运维页直接解析原始姿态帧(lie_done/lie_ready/probe_*),
    // 这里把 /rl_real/posture 原文整包带上, 平台侧不再逐字段拆。
    if (!posture.empty())
        f += ",\"ops_posture\":\"" + JsonEscape(posture) + "\"";
    // BMS 全量电池数据(蓝牙 BMS;离线时不下发,平台显示未连接)
    if (bms.online)
    {
        f += ",\"battery\":{\"online\":true";
        f += ",\"soc\":" + std::to_string(bms.soc);
        f += ",\"soh\":" + std::to_string(bms.soh);
        f += ",\"voltage\":" + Num(bms.voltage);
        f += ",\"current\":" + Num(bms.current);
        f += ",\"remain_ah\":" + Num(bms.remain_ah);
        f += ",\"fcc_ah\":" + Num(bms.fcc_ah);
        f += ",\"dc_ah\":" + Num(bms.dc_ah);
        f += ",\"cycles\":" + std::to_string(bms.cycles);
        f += ",\"mos\":" + Num(bms.mos);
        f += ",\"t1\":" + Num(bms.t1);
        f += ",\"t2\":" + Num(bms.t2);
        f += ",\"t3\":" + Num(bms.t3);
        f += ",\"alarm\":" + std::to_string(bms.alarm);
        f += ",\"pack\":" + std::to_string(bms.pack);
        f += ",\"cells\":" + std::to_string(bms.cells);
        f += ",\"fw\":\"" + JsonEscape(bms.fw) + "\"";
        f += ",\"cell_mv\":[";
        for (size_t i = 0; i < bms.cell_mv.size(); ++i)
        {
            if (i) f += ',';
            f += std::to_string(bms.cell_mv[i]);
        }
        f += "]}";
    }
    // 完整 IMU 原始帧(19 项:四元数/姿态角/加速度/角速度/NED 位置/机体系速度)
    if (!imu.empty() && imu_at != Clock::time_point{} &&
        Clock::now() - imu_at <= std::chrono::seconds(1))
    {
        f += ",\"imu\":{\"quat\":[";
        for (size_t i = 0; i < 4; ++i) { if (i) f += ','; f += imu.size() > i ? Num(imu[i]) : "0"; }
        f += "],\"rpy\":[";
        for (size_t i = 4; i < 7; ++i) { if (i > 4) f += ','; f += imu.size() > i ? Num(imu[i]) : "0"; }
        f += "],\"acc\":[";
        for (size_t i = 7; i < 10; ++i) { if (i > 7) f += ','; f += imu.size() > i ? Num(imu[i]) : "0"; }
        f += "],\"gyro\":[";
        for (size_t i = 10; i < 13; ++i) { if (i > 10) f += ','; f += imu.size() > i ? Num(imu[i]) : "0"; }
        f += "],\"pos\":[";
        for (size_t i = 13; i < 16; ++i) { if (i > 13) f += ','; f += imu.size() > i ? Num(imu[i]) : "0"; }
        f += "],\"vel\":[";
        for (size_t i = 16; i < 19; ++i) { if (i > 16) f += ','; f += imu.size() > i ? Num(imu[i]) : "0"; }
        f += "]}";
    }
    // 完整里程计原始帧 float[7]:x,y,z,yaw,vel_x,vel_y,yaw_rate
    if (!pose.empty() && pose_at != Clock::time_point{} &&
        Clock::now() - pose_at <= std::chrono::seconds(1))
    {
        f += ",\"pose\":{\"x\":" + Num(pose.size() > 0 ? pose[0] : 0.0);
        f += ",\"y\":" + Num(pose.size() > 1 ? pose[1] : 0.0);
        f += ",\"z\":" + Num(pose.size() > 2 ? pose[2] : 0.0);
        f += ",\"yaw\":" + Num(pose.size() > 3 ? pose[3] : 0.0);
        f += ",\"vx\":" + Num(pose.size() > 4 ? pose[4] : 0.0);
        f += ",\"vy\":" + Num(pose.size() > 5 ? pose[5] : 0.0);
        f += ",\"yaw_rate\":" + Num(pose.size() > 6 ? pose[6] : 0.0) + "}";
    }
    // 大脑板雷达 24 线距离(1s 内的新数据才带,断流后自然消失)
    std::vector<double> lidar;
    {
        std::lock_guard<std::mutex> lk(g_lidar_mu);
        if (!g_lidar_rays.empty() && Clock::now() - g_lidar_at <= std::chrono::seconds(1))
            lidar = g_lidar_rays;
    }
    if (!lidar.empty())
    {
        f += ",\"lidar\":[";
        for (size_t i = 0; i < lidar.size(); ++i)
        {
            if (i) f += ',';
            f += Num(lidar[i]);
        }
        f += "]";
    }
    // 关节电机(p,tgt/real pos、vel、tau、kp/kd、温度)与足端法向力估计
    std::vector<float> motors, foot;
    Clock::time_point motors_at, foot_at;
    {
        std::lock_guard<std::mutex> lk(g_act_mu);
        if (g_motors_n) motors.assign(g_motors.begin(), g_motors.begin() + g_motors_n);
        motors_at = g_motors_at;
        if (g_foot_n) foot.assign(g_foot.begin(), g_foot.begin() + g_foot_n);
        foot_at = g_foot_at;
    }
    if (!motors.empty() && motors_at != Clock::time_point{} &&
        Clock::now() - motors_at <= std::chrono::seconds(1))
    {
        // 每块: idx,tgt_pos,real_pos,tgt_vel,real_vel,tgt_tau,real_tau,kp,kd[,temp[,age]]
        const size_t stride = motors.size() % 11 == 0 ? 11 : (motors.size() % 10 == 0 ? 10 : 9);
        const size_t count = motors.size() / stride;
        f += ",\"motors\":[";
        for (size_t i = 0; i < count; ++i)
        {
            const float *b = &motors[i * stride];
            if (i) f += ',';
            f += "{\"i\":" + std::to_string(i);
            f += ",\"p\":" + Num(b[2]);
            f += ",\"v\":" + Num(b[4]);
            f += ",\"tau\":" + Num(b[6]);
            // 目标值 / 刚度 / 阻尼 / 反馈年龄:仪表盘按客户端看板同口径展示
            if (stride >= 11)
            {
                f += ",\"tp\":" + Num(b[1]);
                f += ",\"tv\":" + Num(b[3]);
                f += ",\"tt\":" + Num(b[5]);
                f += ",\"kp\":" + Num(b[7]);
                f += ",\"kd\":" + Num(b[8]);
            }
            if (stride >= 10 && b[9] >= 0.0f)
                f += ",\"temp\":" + Num(b[9]);
            if (stride >= 11 && b[10] >= 0.0f)
                f += ",\"age\":" + Num(b[10]);
            f += "}";
        }
        f += "]";
    }
    if (!foot.empty() && foot_at != Clock::time_point{} &&
        Clock::now() - foot_at <= std::chrono::seconds(1))
    {
        // float[13]: raw[0..3] / filt[4..7] / net[8..11] / tare_valid[12]
        f += ",\"foot_force\":[";
        for (size_t i = 0; i < 4; ++i)
        {
            if (i) f += ',';
            f += foot.size() > 4 + i ? Num(foot[4 + i]) : "0";
        }
        f += "],\"foot_force_raw\":[";
        for (size_t i = 0; i < 4; ++i)
        {
            if (i) f += ',';
            f += foot.size() > i ? Num(foot[i]) : "0";
        }
        f += "],\"foot_force_net\":[";
        for (size_t i = 0; i < 4; ++i)
        {
            if (i) f += ',';
            f += foot.size() > 8 + i ? Num(foot[8 + i]) : "0";
        }
        f += "],\"foot_force_tare\":";
        f += (foot.size() >= 13 && foot[12] > 0.5f) ? "true" : "false";
    }
    f += "}}";
    return f;
}

// ---------------------------------------------------------------- 航点导航
struct Nav
{
    bool        active = false;
    std::string cmd_id;
    double      gx = 0.0, gy = 0.0, speed = 0.4;
    Clock::time_point deadline;
};

void NavFinish(int fd, Nav &nav, bool ok, const std::string &error, const VelFn &vel)
{
    nav.active = false;
    vel(0.0, 0.0);
    std::string f = "{\"type\":\"result\",\"cmd_id\":\"" + JsonEscape(nav.cmd_id) + "\",\"ok\":";
    f += ok ? "true" : "false";
    if (ok) f += ",\"data\":{\"reached\":true}}";
    else    f += ",\"error\":\"" + JsonEscape(error) + "\"}";
    SendLineLocked(fd, f);
}

// 10Hz 航点跟踪:比例控制速度,到点(0.25m)或超时(120s)返回 result
void NavTick(int fd, Nav &nav, const VelFn &vel)
{
    if (!nav.active) return;
    double x = 0.0, y = 0.0, yaw = 0.0;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        x = g_x; y = g_y; yaw = g_yaw;
    }
    const double dx = nav.gx - x;
    const double dy = nav.gy - y;
    if (std::hypot(dx, dy) < 0.25)
    {
        NavFinish(fd, nav, true, std::string(), vel);
        return;
    }
    if (Clock::now() > nav.deadline)
    {
        NavFinish(fd, nav, false, "导航超时", vel);
        return;
    }
    const double target = std::atan2(dy, dx);
    const double err = std::atan2(std::sin(target - yaw), std::cos(target - yaw));
    const double vx = std::min(nav.speed, std::hypot(dx, dy) * 0.8);
    const double wz = std::max(-1.0, std::min(1.0, err * 1.5));
    vel(vx, wz);
}

// -------------------------------------------------------------- 下行指令
void SendAck(int fd, const std::string &cmd_id, bool ok, const std::string &error = std::string())
{
    std::string f = "{\"type\":\"ack\",\"cmd_id\":\"" + JsonEscape(cmd_id) + "\",\"ok\":";
    f += ok ? "true" : "false";
    if (!ok) f += ",\"error\":\"" + JsonEscape(error) + "\"";
    f += "}";
    SendLineLocked(fd, f);
}

void SendResult(int fd, const std::string &cmd_id, bool ok, const std::string &error)
{
    std::string f = "{\"type\":\"result\",\"cmd_id\":\"" + JsonEscape(cmd_id) + "\",\"ok\":";
    f += ok ? "true" : "false";
    if (!ok) f += ",\"error\":\"" + JsonEscape(error) + "\"";
    f += "}";
    SendLineLocked(fd, f);
}

// ---------------------------------------------------------------- 板端运维 ops
// 帧:下行 {"type":"ops","id",...},上行 ops_result / ops_log / ops_log_end
void SendOpsResult(int fd, const std::string &id, bool ok,
                   const std::string &data, const std::string &error)
{
    std::string f = "{\"type\":\"ops_result\",\"id\":\"" + JsonEscape(id) + "\",\"ok\":";
    f += ok ? "true" : "false";
    if (!data.empty()) f += ",\"data\":" + data;
    if (!ok) f += ",\"error\":\"" + JsonEscape(error) + "\"";
    f += "}";
    SendLineLocked(fd, f);
}

// ---------------------------------------------------------------- 数据面
// 平台与大小脑不保证同网、大小脑无外网地址:平台不得直连 8088/9101。
// 平台沿本连接下发 {"type":"data_req","id","res","args"},
// 本机在自身局域网内取数后回 {"type":"data_resp","id","ok","json"|"bin"}。
void SendDataResponse(int fd, const std::string &id, const brain_proxy::Result &r)
{
    std::string f = "{\"type\":\"data_resp\",\"id\":\"" + JsonEscape(id) + "\",\"ok\":";
    f += r.ok ? "true" : "false";
    if (r.ok)
    {
        if (!r.json.empty()) f += ",\"json\":" + r.json;
        if (!r.bin.empty())
        {
            f += ",\"mime\":\"" + JsonEscape(r.mime) + "\"";
            f += ",\"bin\":\"" + board_ops::Base64Encode(r.bin) + "\"";
        }
    }
    else
    {
        f += ",\"error\":\"" + JsonEscape(r.error) + "\"";
    }
    f += "}";
    SendLineLocked(fd, f);
}

// 日志跟随:阻塞在 board_ops::LogStreamStart 中,逐行发送 ops_log,
// 结束(停止或子进程退出)后发 ops_log_end
void RunOpsLogStream(int fd, const std::string &id, const std::string &unit, int lines)
{
    SendOpsResult(fd, id, true,
                  "{\"streaming\":true,\"unit\":\"" + JsonEscape(unit) + "\"}", std::string());

    int        seq = 0;
    const auto emit = [fd, id, unit, &seq](const std::string &text)
    {
        const std::string f = "{\"type\":\"ops_log\",\"id\":\"" + JsonEscape(id)
            + "\",\"unit\":\"" + JsonEscape(unit) + "\",\"line\":\"" + JsonEscape(text)
            + "\",\"seq\":" + std::to_string(++seq) + "}";
        if (!SendLineLocked(fd, f)) board_ops::LogStreamStop();  // 发送失败立即终止流
    };

    board_ops::LogStreamStart(unit, lines, emit);

    const std::string reason = board_ops::LogStreamStopRequested() ? "stop" : "exit";
    SendLineLocked(fd, "{\"type\":\"ops_log_end\",\"id\":\"" + JsonEscape(id)
                       + "\",\"unit\":\"" + JsonEscape(unit)
                       + "\",\"reason\":\"" + reason + "\"}");
}

// ops 分发:除 log_stop(需同步停流)外均在独立线程执行,不阻塞读线程
void HandleOps(int fd, const std::string &line, const CommandFn &command)
{
    const std::string id = JsonIdText(line, "id");
    std::string op, unit, action, path, content, name, arg, text, robot, model, file;
    JsonGetStr(line, "op", op);
    JsonGetStr(line, "unit", unit);
    JsonGetStr(line, "action", action);
    JsonGetStr(line, "path", path);
    JsonGetStr(line, "content", content);
    JsonGetStr(line, "name", name);
    JsonGetStr(line, "arg", arg);
    JsonGetStr(line, "text", text);
    JsonGetStr(line, "robot", robot);
    JsonGetStr(line, "model", model);
    JsonGetStr(line, "file", file);
    int lines = 40;
    double d = 0.0;
    if (JsonGetNum(line, "lines", d) && std::isfinite(d)) lines = static_cast<int>(d);
    int cols = 120, rows = 32;
    if (JsonGetNum(line, "cols", d) && std::isfinite(d)) cols = static_cast<int>(d);
    if (JsonGetNum(line, "rows", d) && std::isfinite(d)) rows = static_cast<int>(d);
    int max_points = 80000;
    if (JsonGetNum(line, "max_points", d) && std::isfinite(d)) max_points = static_cast<int>(d);

    if (op == "log_stop")
    {
        board_ops::LogStreamStop();
        SendOpsResult(fd, id, true, "{\"streaming\":false}", std::string());
        return;
    }
    if (op == "pty_start")
    {
        if (id.empty())
        {
            SendOpsResult(fd, id, false, std::string(), "缺少 id");
            return;
        }
        const auto on_data = [fd, id](const std::string &b64)
        {
            const std::string f = "{\"type\":\"pty_data\",\"id\":\"" + JsonEscape(id)
                + "\",\"data\":\"" + b64 + "\"}";
            if (!SendLineLocked(fd, f)) board_ops::PtyClose(id);  // 发送失败立即关闭会话
        };
        if (board_ops::PtyStart(id, cols, rows, on_data))
        {
            SendOpsResult(fd, id, true, "{\"pty\":true}", std::string());
        }
        else
        {
            SendOpsResult(fd, id, false, std::string(), "PTY 启动失败");
        }
        return;
    }

    const bool is_fs = op == "fs_list" || op == "fs_read" || op == "fs_write"
                    || op == "fs_mkdir" || op == "fs_delete";
    const bool is_map = op == "map_list" || op == "map_read" || op == "map_delete";
    if (!is_fs && !is_map && op != "system" && op != "services" && op != "service"
        && op != "log" && op != "log_start"
        && op != "ps" && op != "net" && op != "dev" && op != "syslog" && op != "about"
        && op != "behavior" && op != "rc" && op != "model_list" && op != "model_switch")
    {
        SendOpsResult(fd, id, false, std::string(), "不支持的 op " + op);
        return;
    }

    if (is_fs || is_map)
    {
        std::thread([fd, id, op, path, content, name, max_points, is_map]()
        {
            const Clock::time_point t0 = Clock::now();
            std::string res;
            if (op == "fs_list")         res = board_ops::FsListJson(path);
            else if (op == "fs_read")    res = board_ops::FsReadJson(path);
            else if (op == "fs_write")   res = board_ops::FsWriteJson(path, content);
            else if (op == "fs_mkdir")   res = board_ops::FsMkdirJson(path);
            else if (op == "map_list")   res = board_ops::MapListJson();
            else if (op == "map_read")   res = board_ops::MapReadJson(name, max_points);
            else if (op == "map_delete") res = board_ops::MapDeleteJson(name);
            else                         res = board_ops::FsDeleteJson(path);

            // board_ops 返回 {"ok":...,"data":...} 或 {"ok":false,"error":...}
            bool        ok = false;
            std::string data, error, raw;
            JsonGetBool(res, "ok", ok);
            if (JsonFindRaw(res, "data", raw)) data = raw;
            JsonGetStr(res, "error", error);
            SendOpsResult(fd, id, ok, data, error);

            // 地图操作:发送完成后记录耗时(map_read 附带 data 长度)
            if (is_map)
            {
                const long long ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
                Log("ops " + op + (name.empty() ? std::string() : " " + name)
                    + " " + std::to_string(ms) + "ms" + (ok ? "" : " 失败")
                    + (op == "map_read" ? " data=" + std::to_string(data.size()) + "B" : ""));
            }
        }).detach();
        return;
    }

    std::thread([fd, id, op, unit, action, lines, name, arg, text, robot, model, file, command]()
    {
        if (op == "system")
        {
            SendOpsResult(fd, id, true, board_ops::SystemJson(), std::string());
        }
        else if (op == "services")
        {
            SendOpsResult(fd, id, true, board_ops::ServicesJson(), std::string());
        }
        else if (op == "service")
        {
            if (!board_ops::ValidUnit(unit))
            {
                SendOpsResult(fd, id, false, std::string(), "不支持的单元 " + unit);
                return;
            }
            if (!board_ops::ValidAction(action))
            {
                SendOpsResult(fd, id, false, std::string(), "不支持的操作 " + action);
                return;
            }
            Log("ops service " + action + " " + unit);
            SendOpsResult(fd, id, true, board_ops::ServiceActionJson(unit, action), std::string());
        }
        else if (op == "log")
        {
            if (unit.empty())
            {
                SendOpsResult(fd, id, false, std::string(), "缺少 unit");
                return;
            }
            SendOpsResult(fd, id, true, board_ops::LogTailJson(unit, lines), std::string());
        }
        else if (op == "ps" || op == "net" || op == "dev" || op == "syslog" || op == "about")
        {
            // board_ops 只读接口统一返回 {"ok":...,"data":...} 包装,此处解包后下发
            std::string res;
            if (op == "ps")          res = board_ops::PsJson();
            else if (op == "net")    res = board_ops::NetJson();
            else if (op == "dev")    res = board_ops::DevJson();
            else if (op == "syslog") res = board_ops::SyslogJson(lines);
            else                     res = board_ops::AboutJson();

            bool        ok = false;
            std::string data, error, raw;
            JsonGetBool(res, "ok", ok);
            if (JsonFindRaw(res, "data", raw)) data = raw;
            JsonGetStr(res, "error", error);
            SendOpsResult(fd, id, ok, data, error);
        }
        else if (op == "behavior")
        {
            // ROS 行为指令白名单(与客户端 ros-bridge.js 保持一致)
            static const char *kAllowed[] = {
                "getup", "getdown", "passive", "locomotion", "vel_stop", "zero",
                "rl_block", "rl_stop", "block", "check_standing",
                "probe_motors", "probe", "probe_motor", "probe_leg",
                "zero_motor", "zero_motors",
                "diff_enable", "diff_disable", "diff_drive", "diff_exit",
            };
            bool allowed = false;
            for (const char *n : kAllowed)
                if (name == n) { allowed = true; break; }
            if (!allowed)
            {
                SendOpsResult(fd, id, false, std::string(), "不支持的行为指令 " + name);
                return;
            }
            // 参数仅允许 [A-Za-z0-9_,.-](电机号/腿名/列表)
            for (char ch : arg)
            {
                if (!std::isalnum(static_cast<unsigned char>(ch)) && ch != ',' && ch != '_'
                    && ch != '-' && ch != '.')
                {
                    SendOpsResult(fd, id, false, std::string(), "非法的指令参数 " + arg);
                    return;
                }
            }
            const std::string text_cmd = arg.empty() ? name : (name + " " + arg);
            command(text_cmd);
            SendOpsResult(fd, id, true, "{\"sent\":\"" + JsonEscape(text_cmd) + "\"}", std::string());
        }
        else if (op == "rc")
        {
            if (text.rfind("rc ", 0) != 0 || text.size() > 160)
            {
                SendOpsResult(fd, id, false, std::string(), "非法的 rc 指令");
                return;
            }
            SendOpsResult(fd, id, true, RcOpsJson(text), std::string());
        }
        else if (op == "model_list" || op == "model_switch")
        {
            std::string res = (op == "model_list")
                ? board_ops::ModelListJson()
                : board_ops::ModelSwitchJson(robot, model, file);
            bool        ok = false;
            std::string data, error, raw;
            JsonGetBool(res, "ok", ok);
            if (JsonFindRaw(res, "data", raw)) data = raw;
            JsonGetStr(res, "error", error);
            SendOpsResult(fd, id, ok, data, error);
        }
        else  // log_start
        {
            if (unit.empty())
            {
                SendOpsResult(fd, id, false, std::string(), "缺少 unit");
                return;
            }
            RunOpsLogStream(fd, id, unit, lines);
        }
    }).detach();
}

// ------------------------------------------------------------ 平台配对令牌
// 平台在 registered / token_rotate 里下发每设备令牌；落盘 0600 后，后续重连
// hello 直接带 token，文件面（地图/模型/任务计划/视频）也统一用它鉴权。
// 未配对时 hello 可带一次性 pair_code（环境变量 JXG_PAIR_CODE 或 config/pair_code）。
std::mutex  g_auth_mu;
std::string g_platform_token;
std::string g_platform_http;
bool        g_auth_loaded = false;

std::string TrimText(const std::string &s)
{
    size_t b = 0, e = s.size();
    while (b < e && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n')) ++b;
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' ||
                     s[e - 1] == '\r' || s[e - 1] == '\n')) --e;
    return s.substr(b, e - b);
}

std::string ConfigDirPath()
{
    const char *home = std::getenv("HOME");
    return jxg_paths::Root() + "/config";
}

std::string AuthFilePath()
{
    if (const char *p = std::getenv("JXG_PLATFORM_AUTH_FILE"); p && *p) return p;
    return ConfigDirPath() + "/platform_auth";
}

std::string PairCodePath()
{
    return ConfigDirPath() + "/pair_code";
}

void LoadAuthLocked()
{
    if (g_auth_loaded) return;
    g_auth_loaded = true;
    std::ifstream f(AuthFilePath());
    if (!f) return;
    std::string line;
    if (std::getline(f, line)) g_platform_token = TrimText(line);
    if (std::getline(f, line)) g_platform_http = TrimText(line);
}

std::string AuthToken()
{
    std::lock_guard<std::mutex> lk(g_auth_mu);
    LoadAuthLocked();
    return g_platform_token;
}

std::string AuthHttpUrl()
{
    std::lock_guard<std::mutex> lk(g_auth_mu);
    LoadAuthLocked();
    return g_platform_http;
}

// 保存令牌/地址；token 为空表示只更新 http_url
bool SaveAuth(const std::string &token, const std::string &http_url,
              bool clear_pair_code)
{
    std::string tok, url;
    {
        std::lock_guard<std::mutex> lk(g_auth_mu);
        LoadAuthLocked();
        if (!token.empty()) g_platform_token = token;
        if (!http_url.empty()) g_platform_http = http_url;
        tok = g_platform_token;
        url = g_platform_http;
    }
    if (tok.empty()) return false;
    const std::string path = AuthFilePath();
    const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0)
    {
        Log("设备令牌落盘失败 " + path);
        return false;
    }
    const std::string body = tok + "\n" + url + "\n";
    const ssize_t n = ::write(fd, body.data(), body.size());
    ::close(fd);
    ::chmod(path.c_str(), 0600);
    if (n != static_cast<ssize_t>(body.size())) return false;
    if (clear_pair_code) ::unlink(PairCodePath().c_str());
    return true;
}

std::string LoadPairCode()
{
    if (const char *p = std::getenv("JXG_PAIR_CODE"); p && *p) return TrimText(p);
    std::ifstream f(PairCodePath());
    std::string line;
    if (std::getline(f, line)) return TrimText(line);
    return std::string();
}

std::mutex             g_brief_mu;
std::map<int, std::string> g_brief_scripts;

void HandleLine(int fd, const std::string &line, const VelFn &vel,
                const CommandFn &command, Nav &nav, bool *saw_welcome)
{
    std::string type;
    if (!JsonGetStr(line, "type", type)) return;

    // 协议 v2.3 §1.1：平台连上后先发 welcome，设备收到后才发 hello。
    if (type == "welcome")
    {
        if (saw_welcome) *saw_welcome = true;
        std::string server;
        JsonGetStr(line, "server", server);
        ConnLog("收到平台 welcome" + (server.empty() ? std::string() : " (" + server + ")"));
        return;
    }
    // 鉴权/协议错误（如 AUTH_FAILED）必须落日志，否则现场只看到反复掉线。
    if (type == "error")
    {
        std::string code, message;
        JsonGetStr(line, "code", code);
        JsonGetStr(line, "message", message);
        ConnLog("平台错误 " + (code.empty() ? std::string("-") : code)
                + (message.empty() ? std::string() : ": " + message));
        return;
    }
    // 平台每 120 次心跳补发一次校时；设备时间戳直接用本机时钟，这里只记录。
    if (type == "time_sync") return;

    // 平台下发任务前推送的交底脚本：缓存后供 /briefing/play 直接播放
    if (type == "briefing_script")
    {
        std::string raw_id, script;
        if (JsonFindRaw(line, "id", raw_id) && JsonFindRaw(line, "script", script))
        {
            int id = 0;
            try { id = std::stoi(raw_id); } catch (...) { id = 0; }
            if (id > 0 && !script.empty())
            {
                std::lock_guard<std::mutex> lk(g_brief_mu);
                g_brief_scripts[id] = script;
                Log("已缓存交底脚本 " + std::to_string(id));
            }
        }
        return;
    }

    // 平台注册回执：首次配对(token)或地址更新；token_rotate 是平台轮换后的新令牌
    if (type == "registered")
    {
        std::string token, http_url;
        JsonGetStr(line, "token", token);
        JsonGetStr(line, "http_url", http_url);
        if (!token.empty())
        {
            if (SaveAuth(token, http_url, true)) ConnLog("平台设备令牌已保存");
        }
        else if (!http_url.empty())
        {
            SaveAuth(std::string(), http_url, false);
        }
        return;
    }
    if (type == "token_rotate")
    {
        std::string token;
        JsonGetStr(line, "token", token);
        if (!token.empty() && SaveAuth(token, std::string(), false))
            ConnLog("平台设备令牌已轮换并保存");
        return;
    }

    if (type == "ping")
    {
        std::string raw;
        std::string ts = JsonFindRaw(line, "ts", raw) ? raw : "null";
        SendLineLocked(fd, "{\"type\":\"pong\",\"ts\":" + ts + "}");
        return;
    }
    if (type == "ops")
    {
        HandleOps(fd, line, command);
        return;
    }
    if (type == "pty_input")
    {
        const std::string id = JsonIdText(line, "id");
        std::string b64, raw;
        JsonGetStr(line, "data", b64);
        if (!board_ops::Base64Decode(b64, &raw))
        {
            Log("pty_input base64 非法 " + id);
            return;
        }
        if (!board_ops::PtyInput(id, raw)) Log("pty_input 写入失败 " + id);
        return;
    }
    if (type == "pty_resize")
    {
        const std::string id = JsonIdText(line, "id");
        int cols = 120, rows = 32;
        double v = 0.0;
        if (JsonGetNum(line, "cols", v) && std::isfinite(v)) cols = static_cast<int>(v);
        if (JsonGetNum(line, "rows", v) && std::isfinite(v)) rows = static_cast<int>(v);
        board_ops::PtyResize(id, cols, rows);
        return;
    }
    if (type == "pty_close")
    {
        board_ops::PtyClose(JsonIdText(line, "id"));
        return;
    }
    if (type == "data_req")
    {
        const std::string id = JsonIdText(line, "id");
        std::string res, args_raw;
        JsonGetStr(line, "res", res);
        if (!JsonFindRaw(line, "args", args_raw) || args_raw == "null") args_raw = "{}";
        // 实时喊话分片: 处理耗时 <1ms,直接按到达顺序执行。
        // 若走线程池,并发请求会乱序写管道,听感就是卡顿/杂音。
        if (res == "voice_stream_start" || res == "voice_stream_chunk"
            || res == "voice_stream_stop")
        {
            const Clock::time_point t0 = Clock::now();
            const brain_proxy::Result r = brain_proxy::Fetch(res, args_raw);
            SendDataResponse(fd, id, r);
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                Clock::now() - t0).count();
            Log("data " + res + (r.ok ? " ok " : " 失败 ") + std::to_string(ms) + "ms");
            return;
        }
        std::thread([fd, id, res, args_raw]()
        {
            const Clock::time_point t0 = Clock::now();
            const brain_proxy::Result r = brain_proxy::Fetch(res, args_raw);
            SendDataResponse(fd, id, r);
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                Clock::now() - t0).count();
            Log("data " + res + (r.ok ? " ok " : " 失败 ") + std::to_string(ms) + "ms");
        }).detach();
        return;
    }
    if (type != "command") return;

    // v2.3 文档的 whip_start 示例用 "id" 而不是 "cmd_id"，两种都接受。
    std::string cmd_id = JsonIdText(line, "cmd_id");
    if (cmd_id.empty()) cmd_id = JsonIdText(line, "id");
    std::string cmd;
    JsonGetStr(line, "cmd", cmd);

    std::string args_raw;
    if (!JsonFindRaw(line, "args", args_raw) || args_raw == "null") args_raw.clear();

    Log("指令 " + cmd + " " + (cmd_id.empty() ? std::string("-") : cmd_id));

    double a = 0.0, b = 0.0;
    if (cmd == "teleop")
    {
        // v2.3：转向轴统一用 yaw_rate，wz 作为旧别名继续兼容；
        // 履带车(agv)只有 vx/yaw_rate 两个轴，vy/vz 由平台过滤后不会下发。
        JsonGetNum(args_raw, "vx", a);
        if (!JsonGetNum(args_raw, "yaw_rate", b)) JsonGetNum(args_raw, "wz", b);
        // 控制权仲裁(方案B): 任何 teleop 速度帧都算平台在控, web 侧据此让位。
        g_remote_last_teleop_ms.store(NowMs());
        RefreshRemoteActive();
        // 履带底盘默认 DISARMED, 速度帧会被静默丢弃: 每 400ms 补一次 enable。
        // watchdog=0.5s, 超过它控制器自动 stop() 回 DISARMED, 故必须持续重上膛。
        // 注意: 此处不得 return, 否则跳过函数末尾的 SendAck 会让平台判定指令失败。
        bool need_arm = false, latched = false;
        {
            std::lock_guard<std::mutex> lk(g_arm_mu);
            latched = g_estop_latched;
            if (!latched)
            {
                const auto now = std::chrono::steady_clock::now();
                need_arm = !g_arm_known ||
                           std::chrono::duration_cast<std::chrono::milliseconds>(now - g_arm_sent).count() >= 400;
                if (need_arm) { g_arm_sent = now; g_arm_known = true; }
            }
        }
        if (latched)
        {
            // 急停已闩锁: 拒绝任何速度帧, 保持卸力。必须 resume 才能恢复遥控。
            vel(0.0, 0.0);
            Log("急停闩锁中, 忽略 teleop 速度帧 (需 resume 解除)");
        }
        else
        {
            if (need_arm) command("enable");   // enable 内部先 stop() 清零目标
            vel(a, b);                          // 故必须在 enable 之后再送本帧速度
        }
    }
    else if (cmd == "stop")
    {
        vel(0.0, 0.0);
        command("vel_stop");
    }
    else if (cmd == "estop")
    {
        // 履带底盘不支持四足的 getdown(控制器直接回 unsupported), 必须用 disable:
        // stop(disarm=True) -> 输出 neutral 并进入 DISARMED, 且置急停闩锁防止自动唤醒。
        vel(0.0, 0.0);
        command("disable");
        {
            std::lock_guard<std::mutex> lk(g_arm_mu);
            g_estop_latched = true;
            g_arm_known = false;   // 恢复后必须重新上膛
            g_remote_estop.store(true);   // M1: 让 web 侧同步感知云端急停
        }
        Log("急停已触发: 已卸力(DISARMED) 并闩锁, 需 resume 解除");
    }
    else if (cmd == "resume")
    {
        // 解除急停: 清闩锁并显式上膛(同样不能用四足的 locomotion)。
        {
            std::lock_guard<std::mutex> lk(g_arm_mu);
            g_estop_latched = false;
            g_arm_known = false;
            g_remote_estop.store(false);
        }
        command("enable");
        Log("急停已解除, 底盘重新上膛(ENABLED)");
    }
    else if (cmd == "light")
    {
        // 本机无灯光执行机构
    }
    else if (cmd == "behavior")
    {
        // v2.3 通用指令 {"name":"...","arg":...}。履带底盘只接受启停类命令，
        // 四足的 getup/getdown/locomotion 等由控制器直接拒绝，这里提前拦截。
        std::string name, arg, raw;
        JsonGetStr(args_raw, "name", name);
        if (JsonFindRaw(args_raw, "arg", raw) && raw != "null")
        {
            if (raw.size() >= 2 && raw.front() == '"')
                arg = JsonUnescape(raw.substr(1, raw.size() - 2));
            else
                arg = raw;
        }
        static const char *kAllowed[] = {"enable", "disable", "vel_stop", "status"};
        bool allowed = false;
        for (const char *n : kAllowed)
            if (name == n) { allowed = true; break; }
        if (!allowed || !arg.empty())
        {
            SendAck(fd, cmd_id, false, "不支持的 behavior " + name);
            return;
        }
        command(name);
        SendAck(fd, cmd_id, true);
        return;
    }
    else if (cmd == "whip_start" || cmd == "whip_close" || cmd == "whip_keyframe")
    {
        // §12：WHIP 建流/关流/关键帧都走 command(不是 data_req)。
        // 平台下发 whip_close，内部资源名是 whip_stop。
        const std::string res = (cmd == "whip_close") ? "whip_stop" : cmd;
        const brain_proxy::Result r = brain_proxy::Fetch(
            res, args_raw.empty() ? std::string("{}") : args_raw);
        SendAck(fd, cmd_id, r.ok, r.ok ? std::string() : r.error);
        return;
    }
    else if (cmd == "nav_cancel")
    {
        if (nav.active)
        {
            vel(0.0, 0.0);
            SendResult(fd, nav.cmd_id, false, "导航已取消");
            nav.active = false;
        }
        else
        {
            vel(0.0, 0.0);
        }
    }
    else if (cmd == "nav_goal")
    {
        if (nav.active)
        {
            vel(0.0, 0.0);
            SendResult(fd, nav.cmd_id, false, "导航已取消");
        }
        nav.active = true;
        nav.cmd_id = cmd_id;
        nav.gx = 0.0;
        nav.gy = 0.0;
        nav.speed = 0.4;
        JsonGetNum(args_raw, "x", nav.gx);
        JsonGetNum(args_raw, "y", nav.gy);
        JsonGetNum(args_raw, "speed", nav.speed);
        nav.deadline = Clock::now() + std::chrono::seconds(120);
        return;  // 由 NavTick 发送 result
    }
    else if (cmd == "dock")
    {
        // dock 是协议里唯一的「长时指令」：必须先 ack，再回 result；
        // 只回其中一个会让平台挂起到 90s 超时。
        SendAck(fd, cmd_id, true);
        SendResult(fd, cmd_id, false, "未配置自动回桩");
        return;
    }
    else
    {
        SendAck(fd, cmd_id, false, "不支持的指令 " + cmd);
        return;
    }

    SendAck(fd, cmd_id, true);
}

std::string HelloFrame(const Config &cfg)
{
    std::string f = "{\"type\":\"hello\"";
    f += ",\"sn\":\"" + JsonEscape(cfg.sn) + "\"";
    f += ",\"name\":\"" + JsonEscape(cfg.name) + "\"";
    f += ",\"model\":\"" + JsonEscape(cfg.model) + "\"";
    // v2.3 新增：仿真标识 + 设备时间戳
    f += ",\"sim\":false";
    f += ",\"ts\":" + Num(EpochSeconds());
    // 已配对设备带每设备令牌；未配对时带一次性配对码（平台校验后下发 token）
    const std::string token = AuthToken();
    if (!token.empty())
    {
        f += ",\"token\":\"" + JsonEscape(token) + "\"";
    }
    else
    {
        const std::string pair_code = LoadPairCode();
        if (!pair_code.empty())
            f += ",\"pair_code\":\"" + JsonEscape(pair_code) + "\"";
    }
    // 链路角色:同 SN 双链路时大脑置 "brain"(JXG_BRIDGE_ROLE),缺省为小脑控制链路
    if (const char *r = std::getenv("JXG_BRIDGE_ROLE"); r && *r)
        f += ",\"role\":\"" + JsonEscape(r) + "\"";

    // §9 能力声明：平台据此过滤 teleop 轴与限值。不声明会回落到机型默认表；
    // 这里主动声明履带车的真实轴/限值，避免平台按 agv 默认 2.5rad/s 下发。
    const auto env_double = [](const char *key, double fallback) -> double
    {
        const char *v = std::getenv(key);
        if (!v || !*v) return fallback;
        const double parsed = std::atof(v);
        return std::isfinite(parsed) && parsed > 0.0 ? parsed : fallback;
    };
    if (cfg.model == "agv")
    {
        const double max_speed = env_double("JXG_MOTION_MAX_SPEED", 0.7);
        const double max_yaw   = env_double("JXG_MOTION_MAX_YAW_RATE", 0.7);
        f += ",\"motion\":{\"dof\":2,\"axes\":[\"vx\",\"yaw_rate\"]";
        f += ",\"max_speed\":" + Num(max_speed);
        f += ",\"max_yaw_rate\":" + Num(max_yaw) + "}";
        f += ",\"frames\":[\"local\"]";
        f += ",\"sensors\":[\"camera:color\",\"camera:ir\",\"lidar\",\"imu\"]";
    }
    else
    {
        f += ",\"motion\":{\"dof\":2,\"axes\":[\"vx\",\"vy\",\"yaw_rate\"]";
        f += ",\"max_speed\":1.5,\"max_yaw_rate\":1.2}";
        f += ",\"frames\":[\"local\"]";
        f += ",\"sensors\":[\"camera:color\",\"lidar\",\"imu\"]";
    }
    f += ",\"version\":\"" + JsonEscape(cfg.version) + "\"}";
    return f;
}

// ---------------------------------------------------------------- 双板中继
int ParseHostPort(const std::string &text, Config *out)
{
    const size_t colon = text.rfind(':');
    if (colon == std::string::npos || colon == 0 || colon + 1 >= text.size()) return 0;
    const std::string host = text.substr(0, colon);
    int port = std::atoi(text.c_str() + colon + 1);
    if (port <= 0 || port > 65535 || host.empty()) return 0;
    out->host = host;
    out->port = port;
    return 1;
}

void RelayPump(int from, int to)
{
    char buf[8192];
    for (;;)
    {
        const ssize_t n = ::recv(from, buf, sizeof buf, 0);
        if (n == 0) break;
        if (n < 0)
        {
            if (errno == EINTR) continue;
            // 上游是 Connect() 留下的非阻塞 socket,暂时无数据不能当成断开
            if (errno == EAGAIN || errno == EWOULDBLOCK)
            {
                pollfd p{from, POLLIN, 0};
                ::poll(&p, 1, 500);
                continue;
            }
            break;
        }
        size_t off = 0;
        while (off < static_cast<size_t>(n))
        {
            const ssize_t w = ::send(to, buf + off, static_cast<size_t>(n) - off,
                                     MSG_NOSIGNAL);
            if (w <= 0)
            {
                if (w < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
                {
                    pollfd p{to, POLLOUT, 0};
                    ::poll(&p, 1, 500);
                    continue;
                }
                ::shutdown(from, SHUT_RDWR);
                return;
            }
            off += static_cast<size_t>(w);
        }
    }
    ::shutdown(to, SHUT_WR);
}

void RelayServe(int cfd)
{
    Config cfg;
    { std::lock_guard<std::mutex> lk(g_cfg_mu); cfg = g_cfg; }
    const int up = Connect(cfg);
    if (up < 0)
    {
        ConnLog("中继: 本板也连不上平台,拒绝对端转发");
        ::close(cfd);
        return;
    }
    // Connect() 返回的是非阻塞 socket;中继要按阻塞方式双向搬运,
    // 否则 recv 一遇 EAGAIN 就误判成对端断开(表现为中继秒断)。
    {
        const int fl = ::fcntl(up, F_GETFL, 0);
        if (fl >= 0) ::fcntl(up, F_SETFL, fl & ~O_NONBLOCK);
    }
    ConnLog("中继: 已为对端板转发一条平台链路");
    std::thread t(RelayPump, up, cfd);
    RelayPump(cfd, up);
    t.join();
    ::close(up);
    ::close(cfd);
    ConnLog("中继: 对端链路已断开");
}

void RelayLoop()
{
    const int port = g_relay_port.load();
    int lfd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0) { Log("中继监听创建失败"); return; }
    const int one = 1;
    ::setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(lfd, reinterpret_cast<sockaddr *>(&addr), sizeof addr) != 0
        || ::listen(lfd, 4) != 0)
    {
        Log("中继监听失败 0.0.0.0:" + std::to_string(port));
        ::close(lfd);
        return;
    }
    g_relay_listen_ok.store(true);
    ConnLog("中继监听 0.0.0.0:" + std::to_string(port));
    while (g_relay_run.load())
    {
        pollfd p{lfd, POLLIN, 0};
        if (::poll(&p, 1, 500) <= 0) continue;
        const int c = ::accept(lfd, nullptr, nullptr);
        if (c >= 0) std::thread(RelayServe, c).detach();
    }
    g_relay_listen_ok.store(false);
    ::close(lfd);
}

std::string RelayModeName(int mode)
{
    return mode == 1 ? "direct" : (mode == 2 ? "relay" : "auto");
}

int LoadRelayMode()
{
    std::string path;
    { std::lock_guard<std::mutex> lk(g_relay_mu); path = g_devcfg_path; }
    if (path.empty()) return 0;
    std::ifstream ifs(path + ".mode");
    std::string text;
    if (!(ifs >> text)) return 0;
    if (text == "direct") return 1;
    if (text == "relay") return 2;
    return 0;
}

void SaveRelayMode(int mode)
{
    std::string path;
    { std::lock_guard<std::mutex> lk(g_relay_mu); path = g_devcfg_path; }
    if (path.empty()) return;
    std::ofstream ofs(path + ".mode", std::ios::trunc);
    if (ofs) ofs << RelayModeName(mode) << "\n";
}

// ---------------------------------------------------------------- 主线程
void ThreadMain(Config cfg, VelFn vel, CommandFn command)
{
    while (g_run.load())
    {
        // 每轮重连都取最新配置,平台参数/中继模式修改后无需重启进程
        { std::lock_guard<std::mutex> lk(g_cfg_mu); cfg = g_cfg; }
        const int mode = g_link_mode.load();
        int fd = -1;
        bool via_relay = false;
        if (mode != 2) fd = Connect(cfg);
        if (fd < 0 && mode != 1)
        {
            std::string peer;
            { std::lock_guard<std::mutex> lk(g_relay_mu); peer = g_peer; }
            if (!peer.empty())
            {
                Config pcfg = cfg;
                if (ParseHostPort(peer, &pcfg))
                {
                    fd = Connect(pcfg);
                    if (fd >= 0)
                    {
                        via_relay = true;
                        ConnLog("直连失败,改走对端中继 " + peer);
                    }
                }
            }
        }
        g_via_relay.store(via_relay);
        if (fd < 0)
        {
            g_connected.store(false);
            ConnLog("连接失败 " + cfg.host + ":" + std::to_string(cfg.port)
                + (mode == 2 ? "（仅中继模式）" : "") + ",3s 后重试");
            if (!WaitRun(3000)) break;
            continue;
        }

        ConnLog("已连接 " + cfg.host + ":" + std::to_string(cfg.port) + ",sn=" + cfg.sn
            + (via_relay ? "（经对端中继）" : ""));
        // §1.1：连上后等平台先发 welcome，再发 hello（10s 内）。
        // 抢发 hello 会被 start_multiplexed 的首字节分流误判，v2.3 明确禁止。
        // 兼容没有 welcome 的旧平台：5s 收不到就仍发 hello，避免永久空等。
        bool hello_sent = false;
        bool saw_welcome = false;
        const auto connected_at = Clock::now();
        g_connected.store(false);
        g_send_fd.store(fd);

        // PTY 子进程退出(EOF/错误)时由读线程回调,这里发 pty_exit 帧
        board_ops::PtySetExitHandler([fd](const std::string &pid_id, int code)
        {
            SendLineLocked(fd, "{\"type\":\"pty_exit\",\"id\":\"" + JsonEscape(pid_id)
                               + "\",\"code\":" + std::to_string(code) + "}");
        });

        std::string buf;
        Nav         nav;
        auto        next_telem = Clock::now();
        auto        next_nav   = Clock::now();
        bool        alive      = true;
        bool        forced     = false;

        while (g_run.load() && alive)
        {
            if (g_force_reconnect.exchange(false)) { alive = false; forced = true; break; }
            pollfd p{fd, POLLIN, 0};
            if (::poll(&p, 1, 100) > 0)
            {
                if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) { alive = false; break; }
                if (p.revents & POLLIN)
                {
                    char    tmp[8192];
                    const ssize_t n = ::recv(fd, tmp, sizeof tmp, 0);
                    if (n > 0) buf.append(tmp, static_cast<size_t>(n));
                    else if (n == 0 || errno != EAGAIN) { alive = false; break; }
                }
            }

            size_t pos = 0;
            while ((pos = buf.find('\n')) != std::string::npos)
            {
                std::string line = buf.substr(0, pos);
                buf.erase(0, pos + 1);
                if (!line.empty() && line.back() == '\r') line.pop_back();
                if (!line.empty()) HandleLine(fd, line, vel, command, nav, &saw_welcome);
            }
            if (buf.size() > 262144)
            {
                Log("下行帧过大,重建连接");
                alive = false;
                break;
            }

            const auto now = Clock::now();
            if (!hello_sent && (saw_welcome || now - connected_at > std::chrono::seconds(5)))
            {
                if (!SendLineLocked(fd, HelloFrame(cfg))) { alive = false; break; }
                hello_sent = true;
                g_connected.store(true);
                ConnLog(saw_welcome ? "welcome 已收到,hello 已发送"
                                    : "5s 未收到 welcome,兼容模式发送 hello");
            }
            RefreshRemoteActive();   // 每 200ms 复核: 平台停发 teleop 超 800ms 即释放控制权
            if (hello_sent && now >= next_telem)
            {
                if (!SendLineLocked(fd, TelemetryFrame())) { alive = false; break; }
                next_telem = now + std::chrono::milliseconds(200);  // 5Hz
            }
            if (nav.active && now >= next_nav)
            {
                NavTick(fd, nav, vel);
                next_nav = now + std::chrono::milliseconds(100);
            }
        }

        if (nav.active) vel(0.0, 0.0);
        board_ops::PtySetExitHandler(nullptr);  // 先摘回调,避免清理时向已断开的 fd 发送
        board_ops::PtyCloseAll();               // 关闭全部 PTY 会话并回收子进程/线程
        board_ops::LogStreamStop();  // 连接断开时终止日志跟随,避免子进程泄漏
        g_remote_last_teleop_ms.store(0);   // 断线立即释放控制权
        RefreshRemoteActive();              // 断线: 让 web 立刻可恢复
        g_send_fd.store(-1);
        ::close(fd);
        g_connected.store(false);
        if (g_run.load())
        {
            if (forced)
            {
                ConnLog("按新设置重连");
                WaitRun(200);
            }
            else
            {
                ConnLog("连接断开,3s 后重连");
                WaitRun(3000);
            }
        }
    }
}
}  // namespace

// ------------------------------------------------------------------ 对外接口
void Start(const Config &cfg, VelFn vel, CommandFn command)
{
    if (g_run.load()) return;
    {
        std::lock_guard<std::mutex> lk(g_cfg_mu);
        g_cfg = cfg;
    }
    {
        std::lock_guard<std::mutex> lk(g_relay_mu);
        g_peer = cfg.peer;
    }
    g_relay_port.store(cfg.relay_port > 0 ? cfg.relay_port : 19101);
    g_link_mode.store(LoadRelayMode());
    g_run.store(true);
    g_thread = std::thread(ThreadMain, cfg, std::move(vel), std::move(command));
    g_lidar_thread = std::thread(LidarLoop, cfg);
    if (cfg.relay_enabled && g_relay_port.load() > 0 && !g_relay_thread.joinable())
    {
        g_relay_run.store(true);
        g_relay_thread = std::thread(RelayLoop);
    }
}

void Stop()
{
    g_run.store(false);
    g_connected.store(false);
    g_force_reconnect.store(true);
    if (g_thread.joinable()) g_thread.join();
    if (g_lidar_thread.joinable()) g_lidar_thread.join();
    g_relay_run.store(false);
    if (g_relay_thread.joinable()) g_relay_thread.join();
}

Config CurrentConfig()
{
    std::lock_guard<std::mutex> lk(g_cfg_mu);
    return g_cfg;
}

bool Connected()
{
    return g_connected.load();
}

std::string PlatformToken()
{
    return AuthToken();
}

std::string PlatformTokenOr(const std::string &fallback)
{
    const std::string saved = AuthToken();
    return saved.empty() ? fallback : saved;
}

std::string PlatformHttpUrl()
{
    return AuthHttpUrl();
}

void UpdatePose(const std::vector<float> &data)
{
    const size_t n = std::min(data.size(), g_pose.size());
    std::lock_guard<std::mutex> lk(g_mu);
    std::copy_n(data.begin(), n, g_pose.begin());
    g_pose_n = n;
    g_pose_at = Clock::now();
    if (n >= 7)
    {
        g_x = data[0]; g_y = data[1]; g_yaw = data[3];
        g_vx = data[4]; g_vy = data[5];
    }
}

// 导航系位姿(履带车): 平台遥测统一走导航系, 与 /navigation_origin + 航点同系。
// 这样 cloud(点云) 与 platform 的换算只剩一次 nav_origin 变换, 不会再出现
// "位置对、朝向差 90°" 的混搭。
void UpdateNavPose(double x, double y, double z, double yaw)
{
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) return;
    std::lock_guard<std::mutex> lk(g_mu);
    g_x = x; g_y = y; g_yaw = yaw;
    // 同步刷新原始里程计帧里的位置部分, 保证 extra.pose 与顶层一致
    if (g_pose_n >= 4)
    {
        g_pose[0] = static_cast<float>(x);
        g_pose[1] = static_cast<float>(y);
        g_pose[2] = static_cast<float>(z);
        g_pose[3] = static_cast<float>(yaw);
    }
}

// 只刷新速度: 速度在 world/nav 两系里只差一个旋转, 平台只用模长判 moving,
// 因此 twist 直接沿用里程计值即可, 不必换算。
void UpdateVelocity(double vx, double vy, double yaw_rate)
{
    if (!std::isfinite(vx) || !std::isfinite(vy)) return;
    std::lock_guard<std::mutex> lk(g_mu);
    g_vx = vx; g_vy = vy;
    if (g_pose_n >= 7)
    {
        g_pose[4] = static_cast<float>(vx);
        g_pose[5] = static_cast<float>(vy);
        g_pose[6] = static_cast<float>(yaw_rate);
    }
}

void UpdateImu(const std::vector<float> &data)
{
    const size_t n = std::min(data.size(), g_imu.size());
    std::lock_guard<std::mutex> lk(g_mu);
    std::copy_n(data.begin(), n, g_imu.begin());
    g_imu_n = n;
    g_imu_at = Clock::now();
    if (n >= 6)
    {
        g_roll = data[4]; g_pitch = data[5];
    }
}

void UpdatePosture(const std::string &json)
{
    std::lock_guard<std::mutex> lk(g_mu);
    g_posture = json;
}

void UpdateMotorState(const std::vector<float> &data)
{
    const size_t n = std::min(data.size(), g_motors.size());
    std::lock_guard<std::mutex> lk(g_act_mu);
    std::copy_n(data.begin(), n, g_motors.begin());
    g_motors_n = n;
    g_motors_at = Clock::now();
}

void UpdateFootForce(const std::vector<float> &data)
{
    const size_t n = std::min(data.size(), g_foot.size());
    std::lock_guard<std::mutex> lk(g_act_mu);
    std::copy_n(data.begin(), n, g_foot.begin());
    g_foot_n = n;
    g_foot_at = Clock::now();
}
// ── 播报进度上行:播报节点经桥回报,不依赖平台 HTTP 地址/令牌 ──
void SendBriefingProgress(int id, const std::string &key, const std::string &state)
{
    if (id <= 0 || !g_connected.load()) return;
    std::string f = "{\"type\":\"briefing_progress\",\"id\":" + std::to_string(id);
    if (!key.empty()) f += ",\"key\":\"" + JsonEscape(key) + "\"";
    f += ",\"state\":\"" + JsonEscape(state) + "\"}";
    std::lock_guard<std::mutex> lk(g_send_mu);
    const int fd = g_send_fd.load();
    if (fd >= 0) SendLine(fd, f);
}

// ── 平台推送的交底脚本缓存：web_server 播报时直接取，不必回连平台 ──
std::string BriefingScript(int id)
{
    std::lock_guard<std::mutex> lk(g_brief_mu);
    const auto it = g_brief_scripts.find(id);
    return it == g_brief_scripts.end() ? std::string() : it->second;
}

// ---------------------------------------------------------------- 平台参数/中继
void SetDeviceCfgPath(const std::string &path)
{
    std::lock_guard<std::mutex> lk(g_relay_mu);
    g_devcfg_path = path;
}

void PrimeConfig(const Config &cfg)
{
    std::lock_guard<std::mutex> lk(g_cfg_mu);
    g_cfg = cfg;
}

std::string PlatformCfgJson()
{
    Config cfg;
    std::string peer, devpath;
    { std::lock_guard<std::mutex> lk(g_cfg_mu); cfg = g_cfg; }
    { std::lock_guard<std::mutex> lk(g_relay_mu); peer = g_peer; devpath = g_devcfg_path; }
    std::ostringstream os;
    os << "{\"ok\":true,\"sn\":\"" << JsonEscape(cfg.sn)
       << "\",\"host\":\"" << JsonEscape(cfg.host)
       << "\",\"port\":" << cfg.port
       << ",\"peer\":\"" << JsonEscape(peer)
       << "\",\"relay_port\":" << g_relay_port.load()
       << ",\"relay_listening\":" << (g_relay_listen_ok.load() ? "true" : "false")
       << ",\"mode\":\"" << RelayModeName(g_link_mode.load())
       << "\",\"connected\":" << (g_connected.load() ? "true" : "false")
       << ",\"via_relay\":" << (g_via_relay.load() ? "true" : "false");
    if (!devpath.empty()) os << ",\"config_path\":\"" << JsonEscape(devpath) << "\"";
    os << "}";
    return os.str();
}

bool SetPlatformTarget(const std::string &host0, int port, std::string *error)
{
    Config cfg;
    { std::lock_guard<std::mutex> lk(g_cfg_mu); cfg = g_cfg; }
    if (host0.empty() || port <= 0 || port > 65535)
    {
        if (error) *error = "平台地址或端口非法";
        return false;
    }
    std::string path;
    { std::lock_guard<std::mutex> lk(g_relay_mu); path = g_devcfg_path; }
    if (path.empty())
    {
        if (error) *error = "设备配置路径未知";
        return false;
    }
    const std::string tmp = path + ".tmp";
    {
        std::ofstream ofs(tmp, std::ios::trunc);
        if (!ofs)
        {
            if (error) *error = "写入配置失败";
            return false;
        }
        ofs << "{\"sn\":\"" << JsonEscape(cfg.sn) << "\",\"host\":\""
            << JsonEscape(host0) << "\",\"port\":" << port << "}\n";
        ofs.flush();
        if (!ofs)
        {
            if (error) *error = "写入配置失败";
            return false;
        }
    }
    if (::rename(tmp.c_str(), path.c_str()) != 0)
    {
        if (error) *error = "保存配置失败";
        return false;
    }
    {
        std::lock_guard<std::mutex> lk(g_cfg_mu);
        g_cfg.host = host0;
        g_cfg.port = port;
    }
    g_force_reconnect.store(true);
    ConnLog("平台参数已更新 " + host0 + ":" + std::to_string(port) + ",准备重连");
    return true;
}

// ============================================================================
// v2.4 协议对齐新增能力
// ============================================================================

// ---------------------------------------------------------------- ROS 订阅流
// 每个 sub_id 起一个 `ros2 topic echo` 常驻子进程，读到一行就发一个 ros_msg 帧。
// 平台 bridge._on_ros_msg 只认 text 字段(YAML 原文)，于是这里原样转发。
namespace
{
struct RosSub
{
    std::string sub_id;
    std::string topic;
    pid_t       pid = -1;
    int         seq = 0;
    std::atomic<bool> stop{false};
    std::thread th;
};

std::mutex                 g_rossub_mu;
std::map<std::string, std::shared_ptr<RosSub>> g_rossubs;

// 单行 ros_msg 上行；与 SendBriefingProgress 同一把发送锁
void SendRosMsg(const std::string &sub_id, const std::string &topic,
                int seq, const std::string &text)
{
    if (!g_connected.load()) return;
    std::string f = "{\"type\":\"ros_msg\",\"id\":\"" + JsonEscape(sub_id)
        + "\",\"topic\":\"" + JsonEscape(topic) + "\",\"seq\":" + std::to_string(seq)
        + ",\"text\":\"" + JsonEscape(text) + "\"}";
    std::lock_guard<std::mutex> lk(g_send_mu);
    const int fd = g_send_fd.load();
    if (fd >= 0) SendLine(fd, f);
}
// 视频预设期望通道集合（preset_sync 记录，供 whip_start 校验/关闭）
std::mutex              g_preset_mu;
std::vector<std::string> g_preset_streams;
}  // namespace

bool RosSubStart(const std::string &sub_id, const std::string &topic,
                 const std::string &type, std::string *error)
{
    if (sub_id.empty())
    {
        if (error) *error = "sub_id 为空";
        return false;
    }
    if (!brain_proxy::ValidateRosName(topic))
    {
        if (error) *error = "topic 不是合法 ROS 话题名";
        return false;
    }
    RosSubStop(sub_id);

    auto sub = std::make_shared<RosSub>();
    sub->sub_id = sub_id;
    sub->topic  = topic;

    // ros2 topic echo 走 pipe，逐行可读；--no-arr 避免大数组刷屏
    std::string echo = "ros2 topic echo " + topic;
    if (!type.empty()) echo += " " + type;
    echo += " --no-arr 2>/dev/null";

    const std::string cmd =
        "bash -c " + brain_proxy::ShellQuoteForShell(
            brain_proxy::RosSetupPrefixForShell() + echo);

    int fds[2];
    if (pipe(fds) != 0)
    {
        if (error) *error = "创建管道失败";
        return false;
    }
    const pid_t pid = fork();
    if (pid < 0)
    {
        close(fds[0]); close(fds[1]);
        if (error) *error = "fork 失败";
        return false;
    }
    if (pid == 0)
    {
        // 子进程：自成进程组，父进程才能用 kill(-pid) 一次性带走整棵进程树。
        // ⚠ 缺这一步时 kill(-pid) 会命中不存在的进程组（静默失败），
        // 只剩 kill(pid) 杀到外层 sh，真正的 ros2(bash->python3) 变孤儿，
        // 只能靠读端关闭触发 SIGPIPE 偶然退出 —— 实测残留不稳定。
        setpgid(0, 0);
        // 子进程：stdout 接到管道写端
        ::close(fds[0]);
        dup2(fds[1], STDOUT_FILENO);
        ::close(fds[1]);
        execl("/bin/sh", "sh", "-c", cmd.c_str(), static_cast<char *>(nullptr));
        _exit(127);
    }
    // 父进程侧也设一次，避免与子进程的 setpgid 竞争（标准 double-setpgid 写法）
    setpgid(pid, pid);
    ::close(fds[1]);
    sub->pid = pid;

    // 读线程：一次读到一行就上行一条
    RosSub *raw = sub.get();
    const int rd = fds[0];
    sub->th = std::thread([raw, rd]() {
        std::string buf;
        char chunk[4096];
        std::string pending;
        while (!raw->stop.load())
        {
            const ssize_t n = ::read(rd, chunk, sizeof(chunk));
            if (n <= 0) break;
            pending.append(chunk, static_cast<size_t>(n));
            size_t pos;
            while ((pos = pending.find('\n')) != std::string::npos)
            {
                std::string line = pending.substr(0, pos);
                pending.erase(0, pos + 1);
                while (!line.empty() && (line.back() == '\r' || line.back() == ' '))
                    line.pop_back();
                if (line.empty() || line == "---") continue;
                if (line.size() > 16384) line.resize(16384);
                SendRosMsg(raw->sub_id, raw->topic, ++raw->seq, line);
            }
        }
        ::close(rd);
    });

    {
        std::lock_guard<std::mutex> lk(g_rossub_mu);
        g_rossubs[sub_id] = sub;
    }
    ConnLog("ros_sub 启动 " + sub_id + " -> " + topic);
    return true;
}

void RosSubStop(const std::string &sub_id)
{
    std::shared_ptr<RosSub> sub;
    {
        std::lock_guard<std::mutex> lk(g_rossub_mu);
        const auto it = g_rossubs.find(sub_id);
        if (it == g_rossubs.end()) return;
        sub = it->second;
        g_rossubs.erase(it);
    }
    sub->stop.store(true);
    if (sub->pid > 0)
    {
        // 杀整个进程组：ros2 是 setup.bash 里的函数，sh -c 会再派生。
        // 子进程已在 fork 后 setpgid(0,0)，故 -pid 才是真正的进程组。
        // 先 SIGTERM 让 ros2 优雅退出并把 SIGPIPE 传给下游，再 SIGKILL 兜底。
        kill(-sub->pid, SIGTERM);
        kill(sub->pid, SIGTERM);
        for (int i = 0; i < 10; ++i)
        {
            if (kill(-sub->pid, 0) != 0) break;   // 组已空
            usleep(20 * 1000);                    // 20ms × 10 = 最多 200ms
        }
        kill(-sub->pid, SIGKILL);
        kill(sub->pid, SIGKILL);
    }
    if (sub->th.joinable()) sub->th.detach();
    ConnLog("ros_sub 停止 " + sub_id);
}

void RosSubStopAll()
{
    std::vector<std::string> ids;
    {
        std::lock_guard<std::mutex> lk(g_rossub_mu);
        for (const auto &kv : g_rossubs) ids.push_back(kv.first);
    }
    for (const auto &id : ids) RosSubStop(id);
}

// ---------------------------------------------------------------- 音量
// 本机音频输出用 ALSA。card0(ES8323) 实际控制喇叭音量的是 Output 1 / Output 2
// (Playback 0-33)，PCM(0-192) 只是 I2S 主音量，单独调它听感几乎无变化。
// 因此音量读写同时作用于 PCM + Output 1 + Output 2；静音走 Speaker 开关。
// ⚠ 曾用 -M(mapped) 调 PCM：本机 PCM 无 dB 映射时 sget 失败，故 sset/sget 分策略。
namespace
{
const char *kVolumeControls[] = {"PCM", "Output 1", "Output 2"};
const char *kMuteSwitch = "Speaker";

// 跑 amixer 并抓输出（简单封装，避免依赖 shell 解析）
std::string Amixer(const std::string &args, bool *ok)
{
    const std::string cmd = "amixer " + args + " 2>/dev/null";
    FILE *fp = popen(cmd.c_str(), "r");
    if (fp == nullptr)
    {
        if (ok) *ok = false;
        return std::string();
    }
    std::string out;
    char buf[1024];
    while (fgets(buf, sizeof(buf), fp) != nullptr) out += buf;
    const int rc = pclose(fp);
    if (ok) *ok = (rc == 0);
    return out;
}
}  // namespace

// 从 amixer sget 输出中解析百分比；无音量能力的控件（如开关）返回 -1。
int ParsePercent(const std::string &out)
{
    const size_t p = out.find('[');
    if (p == std::string::npos) return -1;
    const size_t q = out.find('%', p);
    if (q == std::string::npos) return -1;
    return std::atoi(out.substr(p + 1, q - p - 1).c_str());
}

std::string AudioVolumeJson()
{
    // 以 Output 1 为主（真正决定喇叭响度），回退 PCM
    int percent = -1;
    for (const char *ctl : kVolumeControls)
    {
        bool ok = false;
        const std::string out = Amixer(std::string("-M -c 0 sget \"") + ctl + "\"", &ok);
        if (!ok) continue;
        const int v = ParsePercent(out);
        if (v >= 0) { percent = v; break; }
    }
    if (percent < 0) percent = 0;

    bool mute = false;
    {
        bool ok = false;
        const std::string out = Amixer(std::string("-c 0 sget ") + kMuteSwitch, &ok);
        if (ok && out.find("[off]") != std::string::npos) mute = true;
    }
    return std::string("{\"percent\":") + std::to_string(percent)
        + ",\"mute\":" + (mute ? "true" : "false")
        + ",\"control\":\"" + kVolumeControls[1] + "\"}";
}

bool SetAudioVolume(const std::string &percent, const std::string &mute,
                    std::string *error)
{
    if (!percent.empty())
    {
        const int v = std::atoi(percent.c_str());
        if (v < 0 || v > 100)
        {
            if (error) *error = "percent 必须在 0~100";
            return false;
        }
        // 逐个控件写；任一成功即算通过（部分控件可能无 dB 映射）
        bool any_ok = false;
        for (const char *ctl : kVolumeControls)
        {
            bool ok = false;
            Amixer(std::string("-M -c 0 sset \"") + ctl + "\" " + std::to_string(v) + "%", &ok);
            if (ok) any_ok = true;
        }
        if (!any_ok)
        {
            if (error) *error = "amixer 设置音量失败";
            return false;
        }
    }
    if (!mute.empty())
    {
        const bool off = (mute == "1" || mute == "true" || mute == "on");
        bool ok = false;
        Amixer(std::string("-c 0 sset ") + kMuteSwitch + " " + (off ? "mute" : "unmute"), &ok);
        if (!ok)
        {
            if (error) *error = "amixer 设置静音失败";
            return false;
        }
    }
    return true;
}

// -------------------------------------------------------------- 任务取消播报
void VoiceCancelAnnounce()
{
    // 先中断当前播放，再本地合成播报（平台不下发语音内容）
    std::thread([]() {
        if (voice_bridge::stop) voice_bridge::stop();
        if (voice_bridge::speak) voice_bridge::speak("cancel", "平台任务已取消");
    }).detach();
}

// -------------------------------------------------------------- 视频预设同步
bool ApplyVideoPresets(const std::string &streams_raw, int *applied,
                       std::string *error)
{
    // streams: [{stream,label,codec,resolution,fps,bitrate}, ...]
    // 只取 stream 名做「期望通道集合」；真正的 WHIP 地址由 whip_start 下发，
    // 这里负责记录期望集合并关闭不再需要的通道。
    std::vector<std::string> want;
    size_t pos = 0;
    while ((pos = streams_raw.find("\"stream\"", pos)) != std::string::npos)
    {
        const size_t colon = streams_raw.find(':', pos);
        if (colon == std::string::npos) break;
        const size_t q1 = streams_raw.find('"', colon);
        if (q1 == std::string::npos) break;
        const size_t q2 = streams_raw.find('"', q1 + 1);
        if (q2 == std::string::npos) break;
        std::string name = streams_raw.substr(q1 + 1, q2 - q1 - 1);
        if (!name.empty()) want.push_back(name);
        pos = q2 + 1;
    }

    std::lock_guard<std::mutex> lk(g_preset_mu);
    // 关闭不在新集合里的通道
    for (const auto &old : g_preset_streams)
    {
        if (std::find(want.begin(), want.end(), old) == want.end())
            whip_stream::Close(old);
    }
    g_preset_streams = want;
    if (applied) *applied = static_cast<int>(want.size());
    ConnLog("preset_sync 应用 " + std::to_string(want.size()) + " 路");
    return true;
}

std::string RelayStateJson()
{
    std::string peer;
    { std::lock_guard<std::mutex> lk(g_relay_mu); peer = g_peer; }
    std::ostringstream os;
    os << "{\"ok\":true,\"mode\":\"" << RelayModeName(g_link_mode.load())
       << "\",\"via_relay\":" << (g_via_relay.load() ? "true" : "false")
       << ",\"peer\":\"" << JsonEscape(peer)
       << "\",\"listen_port\":" << g_relay_port.load()
       << ",\"listening\":" << (g_relay_listen_ok.load() ? "true" : "false")
       << ",\"connected\":" << (g_connected.load() ? "true" : "false")
       << "}";
    return os.str();
}

bool SetRelayMode(const std::string &mode, std::string *error)
{
    int m = 0;
    if (mode == "auto") m = 0;
    else if (mode == "direct") m = 1;
    else if (mode == "relay") m = 2;
    else
    {
        if (error) *error = "链路模式只能是 auto/direct/relay";
        return false;
    }
    g_link_mode.store(m);
    SaveRelayMode(m);
    g_force_reconnect.store(true);
    ConnLog("链路模式切换为 " + RelayModeName(m));
    return true;
}

std::string ConnectionLogsJson(int limit)
{
    if (limit <= 0 || limit > 500) limit = 100;
    std::lock_guard<std::mutex> lk(g_connlog_mu);
    std::ostringstream os;
    os << "{\"ok\":true,\"lines\":[";
    const size_t total = g_connlog.size();
    const size_t start = total > static_cast<size_t>(limit) ? total - limit : 0;
    bool first = true;
    for (size_t i = start; i < total; ++i)
    {
        if (!first) os << ",";
        first = false;
        char hhmmss[32] = {0};
        const std::time_t t = static_cast<std::time_t>(g_connlog[i].first);
        std::strftime(hhmmss, sizeof hhmmss, "%H:%M:%S", std::localtime(&t));
        os << "{\"ts\":" << g_connlog[i].first
           << ",\"time\":\"" << hhmmss
           << "\",\"text\":\"" << JsonEscape(g_connlog[i].second) << "\"}";
    }
    os << "]}";
    return os.str();
}

bool RemoteControlActive()
{
    // 顺带刷新一次, 保证调用方拿到的是最新状态(即便后台线程尚未 tick)
    const bool active = (NowMs() - g_remote_last_teleop_ms.load()) <= 800;
    if (active != g_remote_active.load()) g_remote_active.store(active);
    return g_remote_active.load();
}

bool RemoteEstopLatched()
{
    std::lock_guard<std::mutex> lk(g_arm_mu);
    return g_estop_latched;
}

void SetControlChangeFn(std::function<void(bool)> fn)
{
    std::lock_guard<std::mutex> lk(g_cc_mu);
    g_control_change_fn = std::move(fn);
}

}  // namespace platform_bridge
