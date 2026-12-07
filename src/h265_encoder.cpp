// H.265 硬编推流模块实现(RK3576 MPP, GStreamer 管道版)
//
// 设计动因:
//   原生 MPP API 在本机(rk3576 + librockchip-mpp 1.5.0)上 MJPEG 解码环节
//   始终 decode_put_packet -> -1012 (MPP_ERR_BUFFER_FULL), 无法打通。
//   GStreamer 编码用 rockchipmpp 的 mpph265enc(实测 512fps@640x480), 解码用软件 jpegdec
//   因此改由 GStreamer 承担(编码硬、解码软), 本模块只负责喂 JPEG、收 H.265 AU。
//
// 链路: JPEG(appsrc) -> jpegdec -> videoconvert(NV12) -> mpph265enc
//       -> appsink(每 buffer 一个 Annex-B 访问单元)
//
// 对外接口与 MPP 版完全一致, web_server_main.cpp 无需改动。
#include "h265_encoder.hpp"

#include <gst/gst.h>
#include <gst/app/gstappsrc.h>
#include <gst/app/gstappsink.h>
#include <gst/video/video-event.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <iostream>
#include <mutex>
#include <thread>
#include <unistd.h>

namespace {

std::once_flag g_gst_init;

// 扫描 Annex-B 起始码, 判断访问单元是否含 IDR(HEVC NAL type 19/20)
bool AnnexBHasIdr(const uint8_t *p, size_t n, bool avc = false)
{
    for (size_t i = 0; i + 5 < n; ++i) {
        if (p[i] == 0 && p[i + 1] == 0 && p[i + 2] == 1) {
            if (avc) {
                if ((p[i + 3] & 0x1F) == 5) return true;
            } else {
                const int nal_type = (p[i + 3] >> 1) & 0x3F;
                if (nal_type == 19 || nal_type == 20) return true;
            }
            i += 3;
        }
    }
    return false;
}

}  // namespace

struct H265Encoder::Impl
{
    Config cfg;
    PacketCb cb;

    GstElement *pipeline = nullptr;
    GstElement *appsrc = nullptr;
    GstElement *appsink = nullptr;
    GstElement *enc_el = nullptr;
    GstBus *bus = nullptr;
    GstClockTime base_time = 0;
    uint64_t frame_idx = 0;

    std::atomic<bool> run{false};
    std::atomic<bool> ready{false};
    std::atomic<bool> force_idr{false};
    std::thread worker;
    std::mutex start_mu;

    std::string latest_idr;
    mutable std::mutex idr_mu;

    // 输入队列: 只保留最新一帧
    std::mutex in_mu;
    std::vector<uint8_t> pending;
    std::atomic<bool> has_pending{false};

    std::string err;

    bool buildPipeline()
    {
        std::call_once(g_gst_init, [] { gst_init(nullptr, nullptr); });

        const bool avc = cfg.avc;
        const char *enc = avc ? "mpph264enc" : "mpph265enc";
        const int w = cfg.width;
        const int h = cfg.height;
        const int fps = cfg.fps > 0 ? cfg.fps : 25;
        const int bps = cfg.bps > 0 ? cfg.bps : 2000000;
        const int gop = cfg.gop > 0 ? cfg.gop : 30;

        // 用 gst_parse_launch 构建; appsrc 以 JPEG 字节流喂入
        gchar *desc = g_strdup_printf(
            // 用软件 jpegdec 而非 mppjpegdec: 本机 CMA 仅 16MB(已用约 15MB),
            // 硬件 JPEG 解码器分配不到缓冲区, 恒定报 not-negotiated(-4) / No valid frames。
            // 640x480 软件解码 CPU 开销可忽略; 真正的负载在 mpph265enc(实测 512fps)。
            // mpph265enc 要求 NV12, 故 jpegdec 后必须 videoconvert。
            "appsrc name=src is-live=true format=time do-timestamp=false "
                "caps=image/jpeg,framerate=%d/1 ! "
            "jpegdec ! videoconvert ! "
            "video/x-raw,format=NV12,width=%d,height=%d,framerate=%d/1 ! "
            "%s name=enc rc-mode=cbr bps=%d gop=%d header-mode=each-idr ! "
            "appsink name=sink emit-signals=false sync=false max-buffers=4 drop=false",
            fps, w, h, fps, enc, bps, gop);

        GError *gerr = nullptr;
        pipeline = gst_parse_launch(desc, &gerr);
        g_free(desc);
        if (!pipeline || gerr) {
            err = gerr ? gerr->message : "pipeline parse failed";
            if (gerr) g_error_free(gerr);
            if (pipeline) { gst_object_unref(pipeline); pipeline = nullptr; }
            return false;
        }

        appsrc = gst_bin_get_by_name(GST_BIN(pipeline), "src");
        appsink = gst_bin_get_by_name(GST_BIN(pipeline), "sink");
        enc_el = gst_bin_get_by_name(GST_BIN(pipeline), "enc");
        if (!appsrc || !appsink) {
            err = "appsrc/appsink not found";
            return false;
        }

        // appsrc caps 固定在 JPEG; 尺寸交给 decode 从码流得出
        GstCaps *caps = gst_caps_new_simple(
            "image/jpeg",
            "framerate", GST_TYPE_FRACTION, fps, 1,
            nullptr);
        gst_app_src_set_caps(GST_APP_SRC(appsrc), caps);
        gst_caps_unref(caps);
        gst_app_src_set_stream_type(GST_APP_SRC(appsrc), GST_APP_STREAM_TYPE_STREAM);

        bus = gst_element_get_bus(pipeline);
        return true;
    }

    void workerLoop()
    {
        if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
            err = "set_state(PLAYING) failed";
            std::cerr << "[h265-gst] " << err << std::endl;
            return;
        }
        base_time = 0;
        frame_idx = 0;

        const GstClockTime dur_ns =
            GST_SECOND / (cfg.fps > 0 ? cfg.fps : 25);

        while (run.load()) {
            // 0) 强制关键帧请求: 走 GStreamer 标准 force-key-unit 上游事件
            if (force_idr.exchange(false) && enc_el) {
                GstPad *sinkpad = gst_element_get_static_pad(enc_el, "sink");
                if (sinkpad) {
                    GstEvent *ev = gst_video_event_new_downstream_force_key_unit(
                        GST_CLOCK_TIME_NONE, GST_CLOCK_TIME_NONE,
                        GST_CLOCK_TIME_NONE, TRUE, 0);
                    gst_pad_send_event(sinkpad, ev);
                    gst_object_unref(sinkpad);
                }
            }
            // 1) 有新帧则推入 appsrc
            if (has_pending.exchange(false)) {
                std::vector<uint8_t> jpg;
                {
                    std::lock_guard<std::mutex> lk(in_mu);
                    jpg.swap(pending);
                }
                if (!jpg.empty()) {
                    GstBuffer *buf = gst_buffer_new_allocate(nullptr, jpg.size(), nullptr);
                    GstMapInfo mi;
                    gst_buffer_map(buf, &mi, GST_MAP_WRITE);
                    memcpy(mi.data, jpg.data(), jpg.size());
                    gst_buffer_unmap(buf, &mi);
                    gst_buffer_set_size(buf, jpg.size());

                    const GstClockTime pts = frame_idx * dur_ns;
                    GST_BUFFER_PTS(buf) = pts;
                    GST_BUFFER_DTS(buf) = pts;
                    GST_BUFFER_DURATION(buf) = dur_ns;
                    frame_idx++;

                    GstFlowReturn fr = gst_app_src_push_buffer(GST_APP_SRC(appsrc), buf);
                    if (fr != GST_FLOW_OK && fr != GST_FLOW_FLUSHING) {
                        std::cerr << "[h265-gst] push_buffer ret=" << fr << std::endl;
                    }
                }
            }

            // 2) 拉取编码输出(每个 buffer 为一个 Annex-B 访问单元)
            GstSample *smp = gst_app_sink_try_pull_sample(
                GST_APP_SINK(appsink), 5 * GST_MSECOND);
            if (smp) {
                GstBuffer *b = gst_sample_get_buffer(smp);
                GstMapInfo mi;
                if (b && gst_buffer_map(b, &mi, GST_MAP_READ)) {
                    const bool idr = AnnexBHasIdr(mi.data, mi.size, cfg.avc);
                    const auto pts_ns = GST_BUFFER_PTS(b);
                    const uint32_t pts_ms = (pts_ns == GST_CLOCK_TIME_NONE)
                        ? 0u : uint32_t(pts_ns / GST_MSECOND);
                    if (idr) {
                        std::lock_guard<std::mutex> lk(idr_mu);
                        latest_idr.assign(reinterpret_cast<const char *>(mi.data), mi.size);
                        ready.store(true);
                    }
                    if (cb) cb(mi.data, mi.size, pts_ms, idr);
                    gst_buffer_unmap(b, &mi);
                }
                gst_sample_unref(smp);
            }

            // 3) 检查管道错误
            GstMessage *msg = gst_bus_pop_filtered(
                bus, GstMessageType(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
            if (msg) {
                if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
                    GError *e = nullptr;
                    gchar *dbg = nullptr;
                    gst_message_parse_error(msg, &e, &dbg);
                    std::cerr << "[h265-gst] pipeline error: "
                              << (e ? e->message : "?") << std::endl;
                    if (dbg) std::cerr << "  " << dbg << std::endl;
                    if (e) g_error_free(e);
                    g_free(dbg);
                }
                gst_message_unref(msg);
                if (!run.load()) break;
            }
        }

        // 收尾: 发 EOS 冲掉剩余帧
        gst_app_src_end_of_stream(GST_APP_SRC(appsrc));
        gst_element_set_state(pipeline, GST_STATE_NULL);
    }
};

H265Encoder::H265Encoder() : impl_(new Impl()) {}

H265Encoder::~H265Encoder()
{
    stop();
    if (impl_->appsrc) gst_object_unref(impl_->appsrc);
    if (impl_->appsink) gst_object_unref(impl_->appsink);
    if (impl_->enc_el) gst_object_unref(impl_->enc_el);
    if (impl_->bus) gst_object_unref(impl_->bus);
    if (impl_->pipeline) gst_object_unref(impl_->pipeline);
}

bool H265Encoder::start(const Config &cfg, PacketCb cb)
{
    std::lock_guard<std::mutex> lk(impl_->start_mu);
    if (impl_->run.load()) return false;

    impl_->cfg = cfg;
    impl_->cb = std::move(cb);

    if (!impl_->buildPipeline()) {
        std::cerr << "[h265-gst] build failed: " << impl_->err << std::endl;
        return false;
    }

    impl_->run.store(true);
    impl_->worker = std::thread([this] { impl_->workerLoop(); });

    // 等首个 IDR 产出(最多 3s)
    for (int i = 0; i < 60; ++i) {
        if (impl_->ready.load()) break;
        if (!impl_->run.load()) break;
        usleep(50 * 1000);
    }
    std::cout << "[h265-gst] started " << cfg.width << "x" << cfg.height
              << "@" << cfg.fps << " " << (cfg.avc ? "H264" : "H265")
              << " ready=" << (impl_->ready.load() ? 1 : 0) << std::endl;
    return true;
}

void H265Encoder::stop()
{
    std::lock_guard<std::mutex> lk(impl_->start_mu);
    if (!impl_->run.exchange(false)) return;
    if (impl_->worker.joinable()) impl_->worker.join();
    impl_->ready.store(false);
}

bool H265Encoder::ready() const
{
    return impl_->ready.load();
}

void H265Encoder::forceIdr()
{
    impl_->force_idr.store(true);
}

void H265Encoder::feedJpeg(const uint8_t *data, size_t len)
{
    if (!data || len == 0 || !impl_->run.load()) return;
    {
        std::lock_guard<std::mutex> lk(impl_->in_mu);
        impl_->pending.assign(data, data + len);
    }
    impl_->has_pending.store(true);
}

std::string H265Encoder::latestIdr() const
{
    std::lock_guard<std::mutex> lk(impl_->idr_mu);
    return impl_->latest_idr;
}
