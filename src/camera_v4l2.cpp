#include "camera_v4l2.hpp"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <linux/videodev2.h>

namespace camera_v4l2
{
namespace
{

constexpr int kMaxBuffers = 4;

// 每通道运行时状态
struct SlotState
{
    std::mutex mu;
    double last_frame_at = -1.0;
    Stats stats;
};

SlotState g_slots[static_cast<int>(Slot::kCount)];
std::atomic<bool> g_running{false};
std::atomic<bool> g_stop{false};
std::thread g_thread;

double MonotonicNow()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

struct MappedBuffer
{
    void *start = nullptr;
    size_t length = 0;
};

// 一次时间片内的会话：打开->配置->STREAMON->循环取帧->STREAMOFF->关闭
class SliceSession
{
public:
    ~SliceSession() { Close(); }

    // 打开并配置设备。失败返回 false，err 填原因。
    bool Open(const SourceConfig &src, std::string *err)
    {
        fd_ = ::open(src.device.c_str(), O_RDWR | O_NONBLOCK);
        if (fd_ < 0)
        {
            *err = std::string("open 失败: ") + std::strerror(errno);
            return false;
        }

        v4l2_format fmt;
        std::memset(&fmt, 0, sizeof(fmt));
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = static_cast<uint32_t>(src.width);
        fmt.fmt.pix.height = static_cast<uint32_t>(src.height);
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        fmt.fmt.pix.field = V4L2_FIELD_NONE;
        if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0)
        {
            *err = std::string("S_FMT 失败: ") + std::strerror(errno);
            return false;
        }
        // 相机可能不支持请求的分辨率，回退到它自己的默认值；记下来供日志
        width_ = static_cast<int>(fmt.fmt.pix.width);
        height_ = static_cast<int>(fmt.fmt.pix.height);

        // 低帧率上限：不影响实际帧率（由 DQBUF 消费速度决定），
        // 但能让 UVC 协商到较省带宽的 altsetting（无实质帮助，仅作保险）。
        v4l2_streamparm parm;
        std::memset(&parm, 0, sizeof(parm));
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.parm.capture.timeperframe.numerator = 1;
        parm.parm.capture.timeperframe.denominator =
            static_cast<uint32_t>(src.fps > 0 ? src.fps : 25);
        ioctl(fd_, VIDIOC_S_PARM, &parm);   // 失败无妨

        v4l2_requestbuffers req;
        std::memset(&req, 0, sizeof(req));
        req.count = kMaxBuffers;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (ioctl(fd_, VIDIOC_REQBUFS, &req) < 0)
        {
            *err = std::string("REQBUFS 失败: ") + std::strerror(errno);
            return false;
        }

        for (unsigned i = 0; i < req.count; ++i)
        {
            v4l2_buffer buf;
            std::memset(&buf, 0, sizeof(buf));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            if (ioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0)
            {
                *err = std::string("QUERYBUF 失败: ") + std::strerror(errno);
                return false;
            }
            void *p = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE,
                           MAP_SHARED, fd_, buf.m.offset);
            if (p == MAP_FAILED)
            {
                *err = std::string("mmap 失败: ") + std::strerror(errno);
                return false;
            }
            MappedBuffer mb;
            mb.start = p;
            mb.length = buf.length;
            buffers_.push_back(mb);
            if (ioctl(fd_, VIDIOC_QBUF, &buf) < 0)
            {
                *err = std::string("QBUF 失败: ") + std::strerror(errno);
                return false;
            }
        }

        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ioctl(fd_, VIDIOC_STREAMON, &type) < 0)
        {
            // ENOSPC 就是带宽被上一台占着；轮转逻辑会重试
            *err = std::string("STREAMON 失败: ") + std::strerror(errno);
            return false;
        }
        streaming_ = true;
        return true;
    }

    // 在 slice_ms 内持续取帧；每帧调 cb。返回收到的帧数。
    int Pump(int slice_ms, const FrameCallback &cb, Slot slot)
    {
        if (!streaming_) return 0;
        const double deadline = MonotonicNow() + slice_ms / 1000.0;
        int frames = 0;
        uint64_t seq_base = 0;

        while (!g_stop.load())
        {
            const double left = deadline - MonotonicNow();
            if (left <= 0.0) break;

            pollfd pfd{};
            pfd.fd = fd_;
            pfd.events = POLLIN;
            const int wait_ms = static_cast<int>(left * 1000.0) + 1;
            const int pr = poll(&pfd, 1, wait_ms > 50 ? 50 : wait_ms);
            if (pr <= 0) continue;   // 超时或 EINTR，回到循环再判 deadline

            v4l2_buffer buf;
            std::memset(&buf, 0, sizeof(buf));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            if (ioctl(fd_, VIDIOC_DQBUF, &buf) < 0)
            {
                if (errno == EAGAIN) continue;
                break;
            }
            if (buf.index < buffers_.size() && buf.bytesused > 0)
            {
                const uint8_t *data =
                    static_cast<const uint8_t *>(buffers_[buf.index].start);
                // MJPEG 帧首字节必须是 SOI(FF D8)，否则丢弃
                if (buf.bytesused >= 2 && data[0] == 0xFF && data[1] == 0xD8)
                {
                    cb(slot, data, buf.bytesused, seq_base + frames);
                    ++frames;
                }
            }
            if (ioctl(fd_, VIDIOC_QBUF, &buf) < 0) break;
        }
        return frames;
    }

    int width() const { return width_; }
    int height() const { return height_; }

    void Close()
    {
        if (fd_ < 0)
        {
            CloseBuffers();
            return;
        }
        if (streaming_)
        {
            v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            ioctl(fd_, VIDIOC_STREAMOFF, &type);
            streaming_ = false;
        }
        CloseBuffers();
        ::close(fd_);
        fd_ = -1;
    }

private:
    void CloseBuffers()
    {
        for (auto &b : buffers_)
        {
            if (b.start && b.start != MAP_FAILED)
                munmap(b.start, b.length);
        }
        buffers_.clear();
    }

    int fd_ = -1;
    int width_ = 0;
    int height_ = 0;
    bool streaming_ = false;
    std::vector<MappedBuffer> buffers_;
};

void RotateLoop(Config cfg, FrameCallback cb)
{
    int slot_count = static_cast<int>(Slot::kCount);
    uint64_t round = 0;

    while (!g_stop.load())
    {
        bool any = false;
        for (int i = 0; i < slot_count && !g_stop.load(); ++i)
        {
            const Slot slot = static_cast<Slot>(i);
            const SourceConfig &src = cfg.sources[i];
            if (!src.enabled) continue;
            any = true;

            const double t0 = MonotonicNow();
            SliceSession sess;
            std::string err;
            if (!sess.Open(src, &err))
            {
                std::lock_guard<std::mutex> g(g_slots[i].mu);
                if (err.find("STREAMON") != std::string::npos)
                    g_slots[i].stats.streamon_fail++;
                else
                    g_slots[i].stats.open_fail++;
                // 只在前几次打印，避免刷屏
                if (g_slots[i].stats.open_fail + g_slots[i].stats.streamon_fail <= 3)
                {
                    std::printf("[camera-v4l2] %s(%s): %s\n",
                                src.label.c_str(), src.device.c_str(), err.c_str());
                    std::fflush(stdout);
                }
                // 打开失败也要给点喘息，防止空转烧 CPU
                std::this_thread::sleep_for(std::chrono::milliseconds(120));
                continue;
            }

            const int frames = sess.Pump(cfg.slice_ms, cb, slot);
            sess.Close();   // 立刻 STREAMOFF，把设备让给下一台

            const double dt = (MonotonicNow() - t0) * 1000.0;
            {
                std::lock_guard<std::mutex> g(g_slots[i].mu);
                g_slots[i].stats.frames += static_cast<uint64_t>(frames);
                g_slots[i].stats.last_slice_ms = dt;
                if (frames == 0) g_slots[i].stats.timeouts++;
                else g_slots[i].last_frame_at = MonotonicNow();
            }
            // 切换后留极短空档，避免上一台还没完全释放 altsetting 就抢下一台
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        if (any)
        {
            ++round;
            for (int i = 0; i < slot_count; ++i)
            {
                std::lock_guard<std::mutex> g(g_slots[i].mu);
                g_slots[i].stats.rounds = round;
            }
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    }
}

}  // namespace

Config DefaultConfig()
{
    Config c;
    // by-path 是稳定的；1108 机型的三个 USB 口固定为 1.1.1 / 1.1.3 / 1.2.4
    c.sources[static_cast<int>(Slot::Color)].device =
        "/dev/v4l/by-path/platform-xhci-hcd.0.auto-usb-0:1.2.4:1.0-video-index0";
    c.sources[static_cast<int>(Slot::Color)].label = "前视";
    c.sources[static_cast<int>(Slot::Color)].snapshot = "usb3";

    c.sources[static_cast<int>(Slot::Ir1)].device =
        "/dev/v4l/by-path/platform-xhci-hcd.0.auto-usb-0:1.1.1:1.0-video-index0";
    c.sources[static_cast<int>(Slot::Ir1)].label = "左视";
    c.sources[static_cast<int>(Slot::Ir1)].snapshot = "usb1";

    c.sources[static_cast<int>(Slot::Ir2)].device =
        "/dev/v4l/by-path/platform-xhci-hcd.0.auto-usb-0:1.1.3:1.0-video-index0";
    c.sources[static_cast<int>(Slot::Ir2)].label = "右视";
    c.sources[static_cast<int>(Slot::Ir2)].snapshot = "usb2";

    for (auto &s : c.sources)
    {
        s.width = 640;
        s.height = 480;
        s.fps = 25;
        s.enabled = true;
    }
    c.slice_ms = 500;   // 三台一轮约 1.68s < kFreshS 2.0s，每路 4.5fps
    return c;
}

bool Start(const Config &cfg, FrameCallback cb, std::string *error)
{
    if (g_running.load())
    {
        if (error) *error = "采集线程已在运行";
        return false;
    }
    // 预检设备节点是否存在
    int available = 0;
    for (int i = 0; i < static_cast<int>(Slot::kCount); ++i)
    {
        const auto &src = cfg.sources[i];
        if (!src.enabled) continue;
        struct stat st;
        if (::stat(src.device.c_str(), &st) == 0)
            ++available;
        else
            std::printf("[camera-v4l2] %s(%s) 不存在，跳过\n",
                        src.label.c_str(), src.device.c_str());
    }
    if (available == 0)
    {
        if (error) *error = "三路相机设备节点全部不存在";
        return false;
    }

    g_stop.store(false);
    g_running.store(true);
    g_thread = std::thread(RotateLoop, cfg, std::move(cb));
    std::printf("[camera-v4l2] 采集线程已启动 (available=%d, slice=%dms)\n",
                available, cfg.slice_ms);
    std::fflush(stdout);
    return true;
}

void Stop()
{
    if (!g_running.load()) return;
    g_stop.store(true);
    if (g_thread.joinable()) g_thread.join();
    g_running.store(false);
    std::printf("[camera-v4l2] 采集线程已停止\n");
    std::fflush(stdout);
}

double LastFrameAt(Slot slot)
{
    const int i = static_cast<int>(slot);
    if (i < 0 || i >= static_cast<int>(Slot::kCount)) return -1.0;
    std::lock_guard<std::mutex> g(g_slots[i].mu);
    return g_slots[i].last_frame_at;
}

Stats GetStats(Slot slot)
{
    const int i = static_cast<int>(slot);
    if (i < 0 || i >= static_cast<int>(Slot::kCount)) return {};
    std::lock_guard<std::mutex> g(g_slots[i].mu);
    return g_slots[i].stats;
}

bool Running() { return g_running.load(); }

}  // namespace camera_v4l2
