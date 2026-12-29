/*
 * 文件职责（阅读导航）
 * 作用：定义父子进程共用的固定RVF1帧头，携带载荷长度、PTS及帧时长。
 * 数据/调用：C/C++进程间二进制帧边界；两端必须保持同一布局。
 * 定位：主线接口。完整阅读顺序见 docs/00-先读这里-完整录制流程.md。
 */

#ifndef RV_APPSRC_PROTOCOL_H
#define RV_APPSRC_PROTOCOL_H
#include <stdint.h>
/* 本机进程间协议：小端 RVF1，固定 32 字节；不是网络协议。
 * 后接一帧完整的压缩数据。JPEG 与 H.264 由启动参数区分，不在接收端猜测。
 * 生产者提供明确 PTS/时长，避免裸 H.264 丢失原来的采集帧边界和 PTS。
 */
#define RV_APPSRC_MAGIC UINT32_C(0x52564631)
// 本结构按本机 C 布局整体写入 pipe，没有网络字节序转换。
// 两端应来自兼容构建；下面只验证 sizeof=32，不能把它当作跨任意架构/版本的协议协商。
// payload_size 是后续字节数；pts_ns/duration_ns 均为媒体时间纳秒，不是 Unix 日期。
typedef struct rv_appsrc_frame_header {
    uint32_t magic, payload_size;
    uint64_t pts_ns, duration_ns;
    uint32_t width, height;
} rv_appsrc_frame_header;
#if defined(__cplusplus)
static_assert(sizeof(rv_appsrc_frame_header)==32,"RVF1 帧头 ABI 不匹配");
#else
_Static_assert(sizeof(rv_appsrc_frame_header)==32,"RVF1 帧头 ABI 不匹配");
#endif
#endif
