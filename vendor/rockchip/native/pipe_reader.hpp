/*
 * 文件职责（阅读导航）
 * 作用：按固定长度读取子进程管道，HUP后继续排空尾部，区分EOF与截断。
 * 数据/调用：stdin字节 → 完整RVF1头/载荷；供GStreamer子进程接收。
 * 定位：主线实现。完整阅读顺序见 docs/00-先读这里-完整录制流程.md。
 */

#ifndef RV_APPSRC_PIPE_READER_HPP
#define RV_APPSRC_PIPE_READER_HPP
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <poll.h>
#include <unistd.h>
namespace rvcollect {
enum class PipeRead { complete, eof, truncated, failed };
// 非阻塞管道的 HUP 仅表示“不会再写入”，不表示缓冲区已经读空。
// 即使 POLLIN|POLLHUP 同时出现也必须继续 read，直到 read 返回 0。
inline PipeRead read_pipe_exact(int fd,void *data,std::size_t size,const std::atomic_bool *failed=nullptr) {
    auto *bytes=static_cast<unsigned char *>(data);
    const auto original=size;
    while(size) {
        if(failed && failed->load(std::memory_order_acquire)) return PipeRead::failed;
        const auto n=::read(fd,bytes,size);
        if(n>0) { bytes+=n;size-=n;continue; }
        if(n==0) return size==original?PipeRead::eof:PipeRead::truncated;
        if(errno==EINTR) continue;
        if(errno!=EAGAIN && errno!=EWOULDBLOCK) return PipeRead::failed;
        pollfd descriptor{fd,POLLIN,0};
        const auto ready=::poll(&descriptor,1,100);
        if(ready<0 && errno!=EINTR) return PipeRead::failed;
        if(ready>0 && (descriptor.revents&(POLLERR|POLLNVAL))) return PipeRead::failed;
    }
    return PipeRead::complete;
}
} // namespace rvcollect
#endif
