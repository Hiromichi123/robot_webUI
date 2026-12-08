#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// ============================================================================
// V4L2 相机采集器（取代 scripts/camera_sources.py 的 ffmpeg 子进程方案）
//
// 硬件约束（2026-12-07 实测确认）：
//   主控 4 台 USB 相机全部挂在 Bus001 的 480M 拓扑树上，USB 等时带宽按
//   endpoint altsetting 最大包长预留，与分辨率/帧率无关。dmesg 实证：
//     "usb 1-1.1.3: Not enough bandwidth for altsetting 3"
//   即使第二台降到 176x144 仍 ENOSPC。=> 同一时刻只能有一台 STREAMON。
//
// 因此采用「分时独占 + 长切片」策略：
//   - 每台独占一个时间片（默认 480ms），期间持续 DQBUF 拿帧
//   - 切片结束 STREAMOFF 切下一台
//   - 实测：单台 640x480 MJPG 可跑 ~21fps，切换开销 ~250ms/台
//   - 480ms 切片 => 三台一轮约 2.2s，每路等效 ~6fps（原来是 1.3fps）
//   - 注意 kFreshS = 2.0s：轮转周期必须 < 2s 否则平台判断流。
//     实测 400ms 切片 => 三台一轮约 1.95s，是满足新鲜度的最优解。
//
// 用法：start() 后由内部线程轮转，每拿到一帧 JPEG 回调 OnFrame(slot, data, len)。
//       OnFrame 在采集线程内同步调用，实现方需自行尽快返回（内部已单线程串行）。
// ============================================================================
namespace camera_v4l2
{

// 通道定义：与 webrtc_stream / 前端快照名保持一致
//   Color -> usb3 前视  (JPEG, 直送 H265Encoder::feedJpeg)
//   Ir1   -> usb1 左视  (JPEG, 直送 H265Encoder::feedJpeg)
//   Ir2   -> usb2 右视  (JPEG, 直送 H265Encoder::feedJpeg)
enum class Slot
{
    Color = 0,   // 前视
    Ir1   = 1,   // 左视
    Ir2   = 2,   // 右视
    kCount
};

struct SourceConfig
{
    std::string device;      // 稳定路径, 如 /dev/v4l/by-path/... 或 /dev/video73
    std::string label;       // 平台显示名: 前视/左视/右视
    std::string snapshot;    // 快照基名: usb3/usb1/usb2 (web/camera-live/{名}.jpg|json)
    int width  = 640;
    int height = 480;
    int fps    = 25;         // 仅用于协商; 实际由切片决定
    bool enabled = true;
};

struct Config
{
    SourceConfig sources[static_cast<int>(Slot::kCount)];
    int slice_ms = 400;      // 每台独占时长; 三台一轮 = 3*(slice+切换开销)
    int jpeg_quality = 82;   // 仅在需要重编码时使用（当前直出 copy，不用）
};

// 帧回调：data 是完整 JPEG（SOI...EOI），调用方不得持有指针
using FrameCallback =
    std::function<void(Slot slot, const uint8_t *data, size_t len, uint64_t seq)>;

// 设置默认配置：按 by-path 定位三台相机，避免 video 号漂移
Config DefaultConfig();

// 启动采集线程。device 打不开时该通道被跳过并在 stats 里计失败。
// 返回 false 表示线程未能启动（非设备级错误）。
bool Start(const Config &cfg, FrameCallback cb, std::string *error);
void Stop();

// 某通道最近一次成功拿到帧的单调时间（秒）；从未拿到返回 -1
double LastFrameAt(Slot slot);

// 统计信息（供 /api/camera/state 与日志）
struct Stats
{
    uint64_t frames = 0;       // 成功帧数
    uint64_t rounds = 0;       // 轮转圈数
    uint64_t open_fail = 0;    // 打开失败次数
    uint64_t streamon_fail = 0;// STREAMON 失败（带宽被占）次数
    uint64_t timeouts = 0;     // 切片内零帧次数
    double   last_slice_ms = 0;
};

Stats GetStats(Slot slot);

// 全局是否在运行
bool Running();

}  // namespace camera_v4l2
