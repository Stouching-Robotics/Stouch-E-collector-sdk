/*
 * 文件职责（阅读导航）
 * 作用：独立编解码/封装子进程：动态加载GStreamer，接收带PTS的RVF1帧。
 * 数据/调用：JPEG走MPP解码/编码；H.264模式直接封装或返回编码包；退出需排空EOS。
 * 定位：主线实现。完整阅读顺序见 docs/00-先读这里-完整录制流程.md。
 */

/*
 * 中文说明：板端 GStreamer appsrc 子进程。
 *
 * 为什么单独放进程：MPP/GStreamer 出错时不能把主录制器拖进未知状态；
 * 主进程只通过一个有超时的管道发送“帧头 + JPEG”。本程序不包含板端
 * GStreamer 头文件，而是通过 dlopen/dlsym 使用稳定的 GStreamer 1.x 公共
 * 函数 ABI，因此 PC 仍可以交叉编译，真正的 MPP 元素由开发板运行时提供。
 *
 * 数据流：stdin → appsrc(明确 PTS/DURATION) → jpegparse → mppjpegdec
 *       → NV12 → mpph264enc → h264parse → mp4mux → filesink。
 */
#include "pipe_reader.hpp"
#include "rvcollect/codec/appsrc_protocol.h"
#include <dlfcn.h>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <algorithm>
#include <fcntl.h>
#include <atomic>
#include <chrono>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <poll.h>
#include <unistd.h>
#include <vector>
#include <thread>

namespace {

using Ptr = void *;
using GstClockTime = std::uint64_t;
using GstFlowReturn = int;

// GStreamer 公共 ABI 中 GstBuffer 的前缀布局；只访问时间戳字段。
struct MiniObject {
    std::size_t type;
    int refcount;
    int lockstate;
    unsigned flags;
    Ptr copy;
    Ptr dispose;
    Ptr free_func;
    unsigned priv_uint;
    Ptr priv_pointer;
};
struct GstBuffer {
    MiniObject mini_object;
    Ptr pool;
    GstClockTime pts;
    GstClockTime dts;
    GstClockTime duration;
    GstClockTime offset;
    GstClockTime offset_end;
};
struct GError {
    unsigned domain;
    int code;
    char *message;
};
using FrameHeader=rv_appsrc_frame_header;
constexpr std::uint32_t kMagic=RV_APPSRC_MAGIC;
constexpr GstClockTime kNone = ~GstClockTime{0};
constexpr int kStateNull = 1;
constexpr int kStatePlaying = 4;
constexpr int kMessageEos = 1;
constexpr int kMessageError = 2;
constexpr int kMessageWarning = 4;

class Api {
public:
    using GstInit = void (*)(int *, char ***);
    using ParseLaunch = Ptr (*)(const char *, GError **);
    using BinGetByName = Ptr (*)(Ptr, const char *);
    using ElementSetState = int (*)(Ptr, int);
    using ElementGetBus = Ptr (*)(Ptr);
    using BusTimedPopFiltered = Ptr (*)(Ptr, std::uint64_t, unsigned);
    using MessageParse = void (*)(Ptr, GError **, char **);
    using ObjectUnref = void (*)(Ptr);
    using MiniUnref = void (*)(Ptr);
    using BufferNewAllocate = Ptr (*)(Ptr, std::size_t, Ptr);
    using BufferFill = std::size_t (*)(Ptr, std::size_t, const void *, std::size_t);
    using CapsFromString = Ptr (*)(const char *);
    using AppSrcSetCaps = void (*)(Ptr, Ptr);
    using AppSrcPushBuffer = GstFlowReturn (*)(Ptr, Ptr);
    using AppSrcEos = GstFlowReturn (*)(Ptr);
    using ErrorFree = void (*)(GError *);
    using Free = void (*)(Ptr);
    using SignalConnect = unsigned long (*)(Ptr,const char *,void (*)(),Ptr,Ptr,int);
    using FactoryFind = Ptr (*)(const char *);
    SignalConnect signal_connect_{};
    FactoryFind factory_find_{};

    ~Api() {
        if (gst_) dlclose(gst_);
        if (app_) dlclose(app_);
        if (app_plugin_) dlclose(app_plugin_);
        if (glib_) dlclose(glib_);
    }

    bool load(std::string &error) {
        gst_ = dlopen("libgstreamer-1.0.so.0", RTLD_NOW | RTLD_LOCAL);
        app_ = dlopen("libgstapp-1.0.so.0", RTLD_NOW | RTLD_LOCAL);
        // 这块系统镜像把 appsrc ABI 放在 GStreamer plugin 本体，而不是
        // 常见的 libgstapp-1.0.so；两种布局都兼容。
        app_plugin_ = dlopen("/usr/lib/gstreamer-1.0/libgstapp.so", RTLD_NOW | RTLD_LOCAL);
        glib_ = dlopen("libglib-2.0.so.0", RTLD_NOW | RTLD_LOCAL);
        if (!gst_ || (!app_ && !app_plugin_) || !glib_) {
            error = "无法加载 GStreamer 运行库";
            return false;
        }
        return bind(gst_, "gst_init", gst_init_, error) &&
               bind(gst_, "g_signal_connect_data", signal_connect_, error) &&
               bind(gst_, "gst_element_factory_find", factory_find_, error) &&
               bind(gst_, "gst_parse_launch", parse_launch_, error) &&
               bind(gst_, "gst_bin_get_by_name", bin_get_by_name_, error) &&
               bind(gst_, "gst_element_set_state", element_set_state_, error) &&
               bind(gst_, "gst_element_get_bus", element_get_bus_, error) &&
               bind(gst_, "gst_bus_timed_pop_filtered", bus_timed_pop_filtered_, error) &&
               bind(gst_, "gst_message_parse_error", message_parse_error_, error) &&
               bind(gst_, "gst_message_parse_warning", message_parse_warning_, error) &&
               bind(gst_, "gst_object_unref", object_unref_, error) &&
               bind(gst_, "gst_mini_object_unref", mini_unref_, error) &&
               bind(gst_, "gst_buffer_new_allocate", buffer_new_allocate_, error) &&
               bind(gst_, "gst_buffer_fill", buffer_fill_, error) &&
               bind(gst_, "gst_caps_from_string", caps_from_string_, error) &&
               bind_any("gst_app_src_set_caps", app_src_set_caps_, error) &&
               bind_any("gst_app_src_push_buffer", app_src_push_buffer_, error) &&
               bind_any("gst_app_src_end_of_stream", app_src_eos_, error) &&
               bind(glib_, "g_error_free", error_free_, error) &&
               bind(glib_, "g_free", free_, error);
    }

    using PullSample = Ptr (*)(Ptr, std::uint64_t);
    using SampleBuffer = Ptr (*)(Ptr);
    using BufferSize = std::size_t (*)(Ptr);
    using BufferExtract = std::size_t (*)(Ptr, std::size_t, Ptr, std::size_t);
    PullSample pull_sample_{};
    SampleBuffer sample_buffer_{};
    BufferSize buffer_size_{};
    BufferExtract buffer_extract_{};
    bool load_sink(std::string &error) {
        return bind_any("gst_app_sink_try_pull_sample",pull_sample_,error) &&
            bind(gst_,"gst_sample_get_buffer",sample_buffer_,error) &&
            bind(gst_,"gst_buffer_get_size",buffer_size_,error) &&
            bind(gst_,"gst_buffer_extract",buffer_extract_,error);
    }
    GstInit gst_init_{};
    ParseLaunch parse_launch_{};
    BinGetByName bin_get_by_name_{};
    ElementSetState element_set_state_{};
    ElementGetBus element_get_bus_{};
    BusTimedPopFiltered bus_timed_pop_filtered_{};
    MessageParse message_parse_error_{};
    MessageParse message_parse_warning_{};
    ObjectUnref object_unref_{};
    MiniUnref mini_unref_{};
    BufferNewAllocate buffer_new_allocate_{};
    BufferFill buffer_fill_{};
    CapsFromString caps_from_string_{};
    AppSrcSetCaps app_src_set_caps_{};
    AppSrcPushBuffer app_src_push_buffer_{};
    AppSrcEos app_src_eos_{};
    ErrorFree error_free_{};
    Free free_{};

private:
    template <typename T>
    bool bind(void *handle, const char *name, T &target, std::string &error) {
        target = reinterpret_cast<T>(dlsym(handle, name));
        if (!target) {
            error = std::string("缺少 GStreamer 符号：") + name;
            return false;
        }
        return true;
    }

    template <typename T>
    bool bind_any(const char *name, T &target, std::string &error) {
        target = nullptr;
        if (app_) target = reinterpret_cast<T>(dlsym(app_, name));
        if (!target && app_plugin_) target = reinterpret_cast<T>(dlsym(app_plugin_, name));
        if (!target) {
            error = std::string("缺少 GStreamer 符号：") + name;
            return false;
        }
        return true;
    }

    void *gst_ = nullptr;
    void *app_ = nullptr;
    void *app_plugin_ = nullptr;
    void *glib_ = nullptr;
};

int message_type(Ptr message) {
    // GstMessageType 位于 GstMiniObject 之后；这里与现有动态 ABI 适配器
    // 一样只读取类型字段，不依赖板端 GStreamer 头文件。
    return *reinterpret_cast<int *>(static_cast<unsigned char *>(message) + sizeof(MiniObject));
}

std::string error_text(Api &api, GError *error) {
    if (!error) return "未知 GStreamer 错误";
    const std::string text = error->message ? error->message : "未知 GStreamer 错误";
    api.error_free_(error);
    return text;
}

std::string quote_caps(std::uint32_t width, std::uint32_t height, std::uint32_t fps) {
    return "image/jpeg,framerate=(fraction)" + std::to_string(fps) +
           "/1,width=(int)" + std::to_string(width) +
           ",height=(int)" + std::to_string(height);
}

std::string quote_location(const std::string &path) {
    std::string result;
    result.reserve(path.size() + 2);
    for (char ch : path) {
        if (ch == '\\' || ch == '"') result.push_back('\\');
        result.push_back(ch);
    }
    return "\"" + result + "\"";
}

// 阅读本 worker 可分四步：构造管线→持续接收 RVF1 压缩帧→设置 GstBuffer 时间→EOS 回收。
// 常驻模式另开输出线程把 H.264 回传；文件模式让 mp4mux 直接写目标位置。
// 这是独立进程入口，失败用非零退出码和 stderr 日志通知父进程。
int run(int argc, char **argv) {
    if(argc==2 && std::string(argv[1])=="--probe") {
        Api api;std::string error;
        if(!api.load(error)) {std::cerr<<error<<'\n';return 3;}
        api.gst_init_(nullptr,nullptr);
        std::cout<<"{";bool first=true;
        for(const char *name:{"appsrc","appsink","jpegparse","h264parse","mp4mux","videoconvert","mppjpegdec","mppvideodec","mpph264enc"}) {
            Ptr factory=api.factory_find_(name);
            if(!first)std::cout<<",";first=false;
            std::cout<<"\""<<name<<"\":"<<(factory?"true":"false");
            if(factory)api.object_unref_(factory);
        }
        std::cout<<"}\n";return 0;
    }
    if (argc < 9) {
        std::cerr << "用法：rv-gst-appsrc OUTPUT WIDTH HEIGHT FPS PARSER DECODER CONVERTER ENCODER\n";
        return 2;
    }
    const std::string output = argv[1];
    const bool persistent = output == "-";
    const auto width = static_cast<std::uint32_t>(std::stoul(argv[2]));
    const auto height = static_cast<std::uint32_t>(std::stoul(argv[3]));
    const auto fps = static_cast<std::uint32_t>(std::stoul(argv[4]));
    const std::string parser = argv[5];
    const std::string decoder = argv[6];
    const std::string converter = argv[7];
    const std::string encoder = argv[8];
    const bool raw_output=encoder=="raw";
    const bool raw_input=parser=="raw";
    const bool h264_input=parser=="h264parse";
    if(raw_output && !persistent) {std::cerr<<"raw decoder output requires stdout\n";return 2;}

    // passthrough 由启动参数明确选择，表示输入已经是 H.264，只解析封装。
    // 相同 RVF1 头能承载 JPEG 或 H.264，但接收端不能依靠字节猜测格式后自行切换。
    const bool h264_passthrough=parser=="h264parse" && decoder=="passthrough" && encoder=="passthrough";

    Api api;
    std::string error;
    if (!api.load(error)) {
        std::cerr << error << '\n';
        return 3;
    }
    if (persistent && !api.load_sink(error)) { std::cerr << error << '\n';return 3; }
    api.gst_init_(nullptr, nullptr);
    // RV1126 MPP 的 JPEG 解码器和 H.264 编码器同时初始化时容易出现
    // allocator/worker 竞争。正常情况下由 rv-record 父进程持有启动锁，
    // 这样父进程会在拿锁后立即启动本管线并发送首帧，不会先让相机队列
    // 在子进程等待锁时堆积。直接调用本 worker 时仍保留子进程兜底锁。
    const bool parent_holds_startup_lock =
        std::getenv("RVCOLLECT_MPP_PARENT_STARTUP_LOCK") != nullptr;
    const int startup_lock = (parent_holds_startup_lock || h264_passthrough)
        ? -1
        : ::open("/tmp/rv1126-mpp-startup.lock", O_CREAT | O_RDWR, 0644);
    if (startup_lock >= 0) (void)::flock(startup_lock, LOCK_EX);
    const std::string converter_part = converter.empty() ? "" : " ! " + converter;
    // 已核对板端插件的 gstmppenc.c：zero-copy-pkt=true 会把 MppBuffer
    // 引用一直带到下游。SD 暂停写入时不能靠缓存这些硬件包来解耦，必须先
    // 复制已经压缩的 H.264 包到普通内存，再释放 MPP packet；不是软件编码。
    // 默认采用 rc-mode=fixqp qp-init=28（与 PC 端 libx264 crf=28 / NVENC cq=28 对齐），
    // 显著降低腕部 RGB/触觉长录体积并保持画质一致；可通过环境变量覆盖调试。
    const char *env_rc = std::getenv("COLLECTOR_MPP_RC_MODE");
    const char *env_qp = std::getenv("COLLECTOR_MPP_QP");
    const std::string mpp_rc = (env_rc && *env_rc) ? env_rc : "fixqp";
    const std::string mpp_qp = (env_qp && *env_qp) ? env_qp : "28";
    const std::string encoder_part=encoder+
        ((encoder=="mpph264enc" || encoder=="mpph265enc")
            ? (" zero-copy-pkt=false rc-mode=" + mpp_rc + " qp-init=" + mpp_qp)
            : "");
    // 显式 DDR 队列负责吸收存储抖动；这里只保留短管线队列，避免同一路
    // 数据在 GStreamer 内部和采集器里重复占用数十 MiB。
    const std::string storage_queue=" ! queue max-size-buffers=32 max-size-bytes=4194304 max-size-time=0 ! ";
    // 常驻分支只输出压缩 AU，既不保留硬件 buffer，也不在空闲时写 SD。
    const std::string destination = raw_output
        ? "videoconvert ! video/x-raw,format=RGB ! identity name=delivered signal-handoffs=true ! appsink name=encoded sync=false max-buffers=2 drop=false"
        : persistent
        ? "h264parse config-interval=-1 ! video/x-h264,stream-format=byte-stream,alignment=au ! appsink name=encoded sync=false max-buffers=2 drop=false"
        : "h264parse ! video/x-h264,alignment=au ! identity name=delivered signal-handoffs=true" + storage_queue +
          "mp4mux fragment-duration=1000 streamable=true ! filesink buffer-mode=full buffer-size=524288 location=" + quote_location(output);
    const std::string input_part=raw_input?"videoconvert":parser+" ! "+decoder+converter_part;
    const std::string jpeg_description =
        // 这是离线落盘管线，不是预览管线；关闭 is-live 后，MPP 可以
        // 按硬件实际吞吐排空已采集帧，不会被 wall-clock live 节奏额外限制。
        "appsrc name=source is-live=false format=time do-timestamp=false "
        // 主录制器已经通过独立采集队列与 socket 解耦；这里不能再堆积
        // 多帧解码后的 NV12。RV1126 的 MPP buffer 池是有限的，六路各自
        // queue=8 会把大量硬件帧同时挂住，出现 mpp_buffer NULL。每一级
        // 只保留 1 帧，让背压回到主进程的有界 JPEG 队列。
        "block=true max-buffers=1 max-bytes=2097152 ! "
        "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 ! " +
        input_part +
        " ! video/x-raw,format=NV12 ! "
        "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 ! " +
        (raw_output?"":encoder_part+" ! ") + destination;

    // YCTC 本身已经输出 H.264；明确设置每帧 PTS 后仅解析/封装，不占用 MPP。
    const std::string description=h264_passthrough
        ? "appsrc name=source is-live=false format=time do-timestamp=false block=true max-buffers=2 max-bytes=2097152 ! "+destination
        : jpeg_description;

    GError *parse_error = nullptr;
    Ptr pipeline = api.parse_launch_(description.c_str(), &parse_error);
    if (!pipeline) {
        if (startup_lock >= 0) { (void)::flock(startup_lock, LOCK_UN); ::close(startup_lock); }
        std::cerr << "创建 GStreamer 管线失败：" << error_text(api, parse_error) << '\n';
        return 4;
    }
    Ptr source = api.bin_get_by_name_(pipeline, "source");
    Ptr bus = api.element_get_bus_(pipeline);
    if (!source || !bus) {
        if (startup_lock >= 0) { (void)::flock(startup_lock, LOCK_UN); ::close(startup_lock); }
        std::cerr << "GStreamer 管线缺少 appsrc 或 bus\n";
        if (source) api.object_unref_(source);
        if (bus) api.object_unref_(bus);
        api.object_unref_(pipeline);
        return 5;
    }
    const std::string caps_text = h264_input
        ? "video/x-h264,stream-format=(string)byte-stream,alignment=(string)au,framerate=(fraction)"+std::to_string(fps)+"/1"
        : raw_input ? "video/x-raw,format=(string)RGB,width=(int)"+std::to_string(width)+",height=(int)"+std::to_string(height)+",framerate=(fraction)"+std::to_string(fps)+"/1"
                    : quote_caps(width, height, fps);
    // caps 声明输入数据的规格，而不是改变相机实际分辨率。
    // 设置 appsrc caps 后释放本地引用；source 自身保留它需要的引用。
    Ptr caps = api.caps_from_string_(caps_text.c_str());
    api.app_src_set_caps_(source, caps);
    api.mini_unref_(caps);
    std::atomic<std::uint64_t> delivered{0};
    Ptr counter=api.bin_get_by_name_(pipeline,"delivered");
    if(counter) {
        auto handoff=+[](Ptr,Ptr,Ptr data) {++*static_cast<std::atomic<std::uint64_t> *>(data);};
        api.signal_connect_(counter,"handoff",reinterpret_cast<void (*)()>(handoff),&delivered,nullptr,0);
        api.object_unref_(counter);
    }
    if (api.element_set_state_(pipeline, kStatePlaying) == 0) {
        if (startup_lock >= 0) { (void)::flock(startup_lock, LOCK_UN); ::close(startup_lock); }
        std::cerr << "GStreamer 管线无法进入 PLAYING\n";
        api.object_unref_(bus); api.object_unref_(source); api.object_unref_(pipeline);
        return 6;
    }
    // 不在 PLAYING 状态刚建立时释放锁。RV1126 的 MPP 资源真正开始分配
    // 发生在第一帧进入解码/编码器之后；要等本管线至少接受第一帧，下一
    // 路才能初始化，避免六路同时抢占 decoder/encoder buffer。
    bool startup_lock_held = startup_lock >= 0;
    const auto release_startup_lock = [&] {
        if (startup_lock_held) {
            (void)::flock(startup_lock, LOCK_UN);
            ::close(startup_lock);
            startup_lock_held = false;
        }
    };

    // stdin 设为非阻塞，这样 MPP 线程报错时，读取线程最多 100ms 就能
    // 看到 failed 状态并退出；否则 read() 可能永久等不到下一帧。
    const int stdin_flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
    if (stdin_flags >= 0) (void)::fcntl(STDIN_FILENO, F_SETFL, stdin_flags | O_NONBLOCK);

    std::atomic_bool pipeline_failed{false};

    // appsink 与 JPEG 输入同时消费，避免 stdin/stdout 管道相互等满。
    // 输出只借用 GstBuffer 到提取完成，之后立即释放 MPP 的下游引用。
    std::atomic_bool sink_stop{false};
    Ptr sink = persistent ? api.bin_get_by_name_(pipeline,"encoded") : nullptr;
    if (persistent && !sink) { std::cerr << "缺少常驻编码输出\n"; return 5; }
    std::thread sink_thread;
    if (persistent) {
        const int flags=::fcntl(STDOUT_FILENO,F_GETFL,0);
        if(flags>=0) ::fcntl(STDOUT_FILENO,F_SETFL,flags|O_NONBLOCK);
        sink_thread=std::thread([&] {
            auto write_exact=[&](const void *data,std::size_t size) {
                auto *p=static_cast<const unsigned char *>(data);
                const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
                while(size) {
                    const auto n=::write(STDOUT_FILENO,p,size);
                    if(n>0) { p+=n;size-=n;continue; }
                    if(n<0 && errno==EINTR) continue;
                    if(n<0 && (errno==EAGAIN || errno==EWOULDBLOCK) && std::chrono::steady_clock::now()<deadline) {
                        pollfd descriptor{STDOUT_FILENO,POLLOUT,0};::poll(&descriptor,1,50);continue;
                    }
                    return false;
                }
                return size==0;
            };
            while(true) {
                const bool stopping=sink_stop.load();
                Ptr sample=api.pull_sample_(sink,stopping ? 0ULL : 100'000'000ULL);
                if(!sample) {
                    if(stopping) break;
                    continue;
                }
                Ptr buffer=api.sample_buffer_(sample);
                const auto size=buffer?api.buffer_size_(buffer):0;
                bool ok=size>0 && size<=32U*1024U*1024U;
                FrameHeader header{};
                std::vector<unsigned char> data;
                if(ok) {
                    const auto *b=static_cast<const GstBuffer *>(buffer);
                    header={kMagic,static_cast<std::uint32_t>(size),b->pts,b->duration,width,height};
                    data.resize(size);ok=api.buffer_extract_(buffer,0,data.data(),size)==size;
                }
                // sample 拥有借来的 GstBuffer 引用。先把压缩字节提取到普通 vector，
                // 再释放 sample，后续 pipe 变慢时只保留普通压缩内存，不继续占着下游 buffer 引用。
                api.mini_unref_(sample);
                if(!ok || !write_exact(&header,sizeof(header)) || !write_exact(data.data(),data.size())) {
                    pipeline_failed=true;break;
                }
            }
        });
    }
    std::size_t count = 0;
    bool success = true;
    std::chrono::nanoseconds max_header_read{0};
    std::chrono::nanoseconds max_payload_read{0};
    std::chrono::nanoseconds max_buffer_prepare{0};
    std::chrono::nanoseconds max_push_buffer{0};
    std::chrono::nanoseconds max_frame_total{0};
    std::size_t slow_frames = 0;
    while (true) {
        const auto frame_started = std::chrono::steady_clock::now();
        // 常驻期间也读取总线错误，不能等下一次 EOS 才发现 MPP 已经失败。
        // 不取 EOS 消息，正常结束仍由下面的完整收尾路径确认。
        for(int i=0;i<16;++i) {
            Ptr message=api.bus_timed_pop_filtered_(bus,0,kMessageError|kMessageWarning);
            if(!message) break;
            const auto type=message_type(message);GError *detail=nullptr;char *debug=nullptr;
            if(type==kMessageError) api.message_parse_error_(message,&detail,&debug);
            else api.message_parse_warning_(message,&detail,&debug);
            std::cerr << (type==kMessageError?"GStreamer error: ":"GStreamer warning: ") << error_text(api,detail) << '\n';
            if(debug) {std::cerr << "debug: " << debug << '\n';api.free_(debug);}
            api.mini_unref_(message);
            if(type==kMessageError) {pipeline_failed=true;success=false;break;}
        }
        if(!success) break;
        FrameHeader header{};
        // 只在下一帧头的起点读到 EOF 才是完整输入结束。
        // 头或 payload 读到一半断开属于协议截断；不能照常 EOS 后报告成功。
        const auto header_started = std::chrono::steady_clock::now();
        const auto input=rvcollect::read_pipe_exact(STDIN_FILENO,&header,sizeof(header),&pipeline_failed);
        const auto header_read = std::chrono::steady_clock::now() - header_started;
        if(input!=rvcollect::PipeRead::complete) {
            if(input!=rvcollect::PipeRead::eof) {
                std::cerr << "输入帧头截断或管道读取失败\n";
                success=false;
            }
            break;
        }
        if (header.magic != kMagic || header.payload_size == 0 ||
            header.payload_size > 32U * 1024U * 1024U ||
            header.width != width || header.height != height) {
            std::cerr << "收到非法压缩帧头\n";
            success = false;
            break;
        }
        const auto payload_started = std::chrono::steady_clock::now();
        std::vector<unsigned char> payload(header.payload_size);
        const auto payload_result =
            rvcollect::read_pipe_exact(STDIN_FILENO,payload.data(),payload.size(),&pipeline_failed);
        const auto payload_read = std::chrono::steady_clock::now() - payload_started;
        if (payload_result != rvcollect::PipeRead::complete) {
            std::cerr << "输入压缩帧尾部不完整，拒绝成功收尾\n";
            success = false;
            break;
        }
        const auto prepare_started = std::chrono::steady_clock::now();
        Ptr buffer = api.buffer_new_allocate_(nullptr, payload.size(), nullptr);
        if (!buffer || api.buffer_fill_(buffer, 0, payload.data(), payload.size()) != payload.size()) {
            std::cerr << "GstBuffer 分配或填充失败\n";
            if (buffer) api.mini_unref_(buffer);
            success = false;
            break;
        }
        const auto buffer_prepare = std::chrono::steady_clock::now() - prepare_started;
        // 纳秒 PTS/DTS 与 duration 由父进程给定，此处不按 worker 收到数据的时刻重新打戳。
        // offset 是本 worker 输入样本索引，便于追踪；它不同于相机原始硬件序号。
        auto *gst_buffer = static_cast<GstBuffer *>(buffer);
        gst_buffer->pts = gst_buffer->dts = header.pts_ns;
        gst_buffer->duration = header.duration_ns;
        gst_buffer->offset = count;
        gst_buffer->offset_end = count + 1;
        // gst_app_src_push_buffer 接管这份 buffer 引用，包括返回非成功 flow 的情况。
        // 调用后不能再用本地指针修改或手动 unref 同一引用，否则可能造成重复释放。
        const auto push_started = std::chrono::steady_clock::now();
        const GstFlowReturn flow = api.app_src_push_buffer_(source, buffer);
        const auto push_buffer = std::chrono::steady_clock::now() - push_started;
        const auto frame_total = std::chrono::steady_clock::now() - frame_started;
        max_header_read = std::max(max_header_read, header_read);
        max_payload_read = std::max(max_payload_read, payload_read);
        max_buffer_prepare = std::max(max_buffer_prepare, buffer_prepare);
        max_push_buffer = std::max(max_push_buffer, push_buffer);
        max_frame_total = std::max(max_frame_total, frame_total);
        if (frame_total > std::chrono::milliseconds(100)) {
            ++slow_frames;
            std::cerr << "GST input slow: offset=" << count
                      << " total_ms="
                      << std::chrono::duration_cast<std::chrono::milliseconds>(frame_total).count()
                      << " header_ms="
                      << std::chrono::duration_cast<std::chrono::milliseconds>(header_read).count()
                      << " payload_ms="
                      << std::chrono::duration_cast<std::chrono::milliseconds>(payload_read).count()
                      << " prepare_ms="
                      << std::chrono::duration_cast<std::chrono::milliseconds>(buffer_prepare).count()
                      << " push_ms="
                      << std::chrono::duration_cast<std::chrono::milliseconds>(push_buffer).count()
                      << '\n';
        }
        if (flow != 0) {
            std::cerr << "appsrc push-buffer 失败，flow=" << flow << '\n';
            release_startup_lock();
            success = false;
            break;
        }
        ++count;
        if (count == 1 && startup_lock_held) {
            // appsrc 接收第一帧不等于 MPP 已经完成 decoder/encoder
            // 初始化。mp4mux 在录制过程中可能只把很小的 MP4 头留在
            // filesink，不能可靠地用文件大小判断首个编码帧是否已经
            // 刷出。因此这里使用已经在实机上验证过的固定稳定窗口：
            // 首帧成功送入 appsrc 后继续保持锁 2 秒，让 decoder 的首个
            // output buffer、encoder 的首个 IDR 和 MPP worker 完成初始化。
            // 这个等待只发生在启动阶段，不降低录制分辨率和帧率。
            ::usleep(2'000'000);
            release_startup_lock();
        }
    }
    std::cerr << "GST input timing: frames=" << count << " slow_frames=" << slow_frames
              << " max_header_ms="
              << std::chrono::duration_cast<std::chrono::milliseconds>(max_header_read).count()
              << " max_payload_ms="
              << std::chrono::duration_cast<std::chrono::milliseconds>(max_payload_read).count()
              << " max_prepare_ms="
              << std::chrono::duration_cast<std::chrono::milliseconds>(max_buffer_prepare).count()
              << " max_push_ms="
              << std::chrono::duration_cast<std::chrono::milliseconds>(max_push_buffer).count()
              << " max_total_ms="
              << std::chrono::duration_cast<std::chrono::milliseconds>(max_frame_total).count()
              << '\n';
    release_startup_lock();
    // 正常输入结束后，发送 appsrc EOS 只是请求：真正完成还须等 bus 的 EOS 消息。
    // 这时 mp4mux 才能补齐 moov；GStreamer ERROR 或等待超时均会使退出码失败。
    const auto input_completed=std::chrono::steady_clock::now();
    if (success && count > 0 && !pipeline_failed.load(std::memory_order_acquire) &&
        api.app_src_eos_(source) == 0) {
        bool got_eos = false;
        const auto eos_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (!got_eos && std::chrono::steady_clock::now() < eos_deadline) {
            Ptr message = api.bus_timed_pop_filtered_(bus, 100ULL * 1'000'000ULL,
                                                      kMessageEos | kMessageError | kMessageWarning);
            if (!message) continue;
            const int type = message_type(message);
            if (type == kMessageEos) {
                got_eos = true;
            } else if (type == kMessageError || type == kMessageWarning) {
                GError *message_error = nullptr;
                char *debug = nullptr;
                if (type == kMessageError) {
                    api.message_parse_error_(message, &message_error, &debug);
                } else {
                    api.message_parse_warning_(message, &message_error, &debug);
                }
                std::cerr << (type == kMessageError ? "GStreamer error: " : "GStreamer warning: ")
                          << error_text(api, message_error) << '\n';
                if (debug) {
                    std::cerr << "debug: " << debug << '\n';
                    api.free_(debug);
                }
                if (type == kMessageError) success = false;
            }
            api.mini_unref_(message);
            if (!success) break;
        }
        if (!got_eos) {
            std::cerr << "等待 GStreamer EOS 超时\n";
            success = false;
        }
    } else {
        success = false;
    }
    const auto eos_completed=std::chrono::steady_clock::now();
    std::cerr << "收尾计时 eos_ms=" << std::chrono::duration_cast<std::chrono::milliseconds>(eos_completed-input_completed).count() << '\n';
    // 先通知并 join 输出线程，再销毁它使用的 sink/pipeline 对象。
    // 最后切 NULL 释放设备与插件资源；EOS 完成与切 NULL 释放分别计时，方便定位保存慢。
    sink_stop=true;
    if(sink_thread.joinable()) sink_thread.join();
    if(sink) api.object_unref_(sink);
    api.element_set_state_(pipeline, kStateNull);
    std::cerr << "收尾计时 null_ms=" << std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-eos_completed).count() << '\n';
    api.object_unref_(bus);
    api.object_unref_(source);
    api.object_unref_(pipeline);
    success=success && !pipeline_failed.load();
    if(!persistent && delivered.load()!=count)success=false;
    std::cerr<<"COLLECTOR_RESULT {\"backend\":\"mpp\",\"frames_in\":"<<count
             <<",\"packets_out\":"<<delivered.load()<<",\"streaming\":true,\"closed\":"
             <<(success?"true":"false")<<"}\n";
    return success ? 0 : 7;
}

} // namespace

int main(int argc, char **argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception &exception) {
        std::cerr << "appsrc worker 异常：" << exception.what() << '\n';
        return 8;
    }
}
