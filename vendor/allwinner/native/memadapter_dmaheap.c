// SPDX-License-Identifier: MIT
#define _GNU_SOURCE
/* KICKPI H618 / Linux 5.4.125 MemAdapter.
 * Derived from Evsdrg/lubancat-a1io-mainline native_memadapter_bridge.c (MIT).
 * Allocates DMA-BUFs from cedar_heap; maps them through stock Cedar's IOMMU.
 * CPU mappings use write-combining memory, so flush_cache is a barrier.
 */
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <unistd.h>
#include <linux/dma-heap.h>

#define CEDAR_DEVICE "/dev/cedar_dev"
#define CEDAR_PAGE_SIZE 4096U
#define IOCTL_GET_IOMMU_ADDR 0x502
#define IOCTL_FREE_IOMMU_ADDR 0x503
#define IOCTL_FLUSH_CACHE_RANGE 0x506
struct cedar_iommu { int fd; uint32_t addr; };
struct cache_range { unsigned long start, end; };

/* ABI copied from CedarX's public sc_interface.h. */
struct ScMemOpsS {
    int (*open)(void);
    void (*close)(void);
    int (*total_size)(void);
    void *(*palloc)(int, void *, void *);
    void (*pfree)(void *, void *, void *);
    void (*flush_cache)(void *, int);
    void *(*ve_get_phyaddr)(void *);
    void *(*ve_get_viraddr)(void *);
    void *(*cpu_get_phyaddr)(void *);
    void *(*cpu_get_viraddr)(void *);
    int (*mem_set)(void *, int, size_t);
    int (*mem_cpy)(void *, void *, size_t);
    int (*mem_read)(void *, void *, size_t);
    int (*mem_write)(void *, void *, size_t);
    int (*setup)(void);
    int (*shutdown)(void);
    void *(*palloc_secure)(int, void *, void *);
    unsigned int (*get_ve_addr_offset)(void);
};

/* Some CedarX VENC builds copy an extended table with a non-cached allocator
 * immediately after palloc. */
struct NativeVdecScMemOpsS {
    int (*open)(void); int (*open2)(void *, void *); void (*close)(void);
    int (*total_size)(void); void *(*palloc)(int, void *, void *);
    void *(*palloc_no_cache)(int, void *, void *); void (*pfree)(void *, void *, void *);
    void (*flush_cache)(void *, int); void *(*ve_get_phyaddr)(void *);
    void *(*ve_get_viraddr)(void *); void *(*cpu_get_phyaddr)(void *);
    void *(*cpu_get_viraddr)(void *); int (*mem_set)(void *, int, size_t);
    int (*mem_cpy)(void *, void *, size_t); int (*mem_read)(void *, void *, size_t);
    int (*mem_write)(void *, void *, size_t); int (*setup)(void); int (*shutdown)(void);
    unsigned int (*get_ve_addr_offset)(void); int (*get_debug_info)(char *, int);
    int (*get_vir_by_fd)(int, void *); int (*get_phy_by_fd)(int, void *);
    int (*free_phy_by_fd)(int, unsigned long); int (*get_fd_by_vir)(void *);
};

struct bridge_buffer {
    struct bridge_buffer *next;
    void *virt;
    uint32_t handle;
    uint32_t size;
    uint64_t dma_addr;
};

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_fd = -1;
static int g_udmabuf = -1;
static unsigned int g_refcount;
static struct bridge_buffer *g_buffers;

#define BRIDGE_DEBUG(...) do { if (getenv("CEDAR_BRIDGE_DEBUG")) fprintf(stderr, __VA_ARGS__); } while (0)

static struct bridge_buffer *find_virt(const void *address)
{
    struct bridge_buffer *buffer;
    uintptr_t value = (uintptr_t)address;

    for (buffer = g_buffers; buffer; buffer = buffer->next) {
        uintptr_t start = (uintptr_t)buffer->virt;
        if (value >= start && value < start + buffer->size)
            return buffer;
    }
    return NULL;
}

static struct bridge_buffer *find_dma(uintptr_t address)
{
    struct bridge_buffer *buffer;

    for (buffer = g_buffers; buffer; buffer = buffer->next) {
        if (address >= buffer->dma_addr && address < buffer->dma_addr + buffer->size)
            return buffer;
    }
    return NULL;
}

static int bridge_open(void)
{
    int result = 0;

    pthread_mutex_lock(&g_lock);
    if (g_refcount++ == 0) {
        g_fd = open(CEDAR_DEVICE, O_RDWR | O_CLOEXEC);
        g_udmabuf = open("/dev/cedar_heap", O_RDWR | O_CLOEXEC);
        if (g_fd < 0 || g_udmabuf < 0) {
            if(g_fd>=0) close(g_fd);
            if(g_udmabuf>=0) close(g_udmabuf);
            g_fd=g_udmabuf=-1;
            g_refcount = 0;
            BRIDGE_DEBUG("MemAdapter: open %s failed: %s\n", CEDAR_DEVICE, strerror(errno));
            result = -1;
        }
		else
			BRIDGE_DEBUG("MemAdapter: opened %s (fd=%d)\n", CEDAR_DEVICE, g_fd);
    }
    pthread_mutex_unlock(&g_lock);
    return result;
}

static void bridge_free_buffer(struct bridge_buffer *buffer)
{
    if (!buffer) return;
    struct cedar_iommu request = { .fd = (int)buffer->handle, .addr = buffer->dma_addr };
    if (g_fd >= 0 && ioctl(g_fd, IOCTL_FREE_IOMMU_ADDR, &request)) perror("unmap IOMMU");
    munmap(buffer->virt, buffer->size);
    close((int)buffer->handle);
    free(buffer);
}

static int bridge_open2(void *ve_ops, void *ve_self)
{
    (void)ve_ops;
    (void)ve_self;
    return bridge_open();
}

static void bridge_close(void)
{
    struct bridge_buffer *buffer;

    pthread_mutex_lock(&g_lock);
    if (!g_refcount || --g_refcount) {
        pthread_mutex_unlock(&g_lock);
        return;
    }
    while ((buffer = g_buffers) != NULL) {
        g_buffers = buffer->next;
        bridge_free_buffer(buffer);
    }
    if (g_fd >= 0) {
        close(g_fd);
        g_fd = -1;
    }
    if(g_udmabuf>=0) { close(g_udmabuf); g_udmabuf=-1; }
    pthread_mutex_unlock(&g_lock);
}

static void *bridge_palloc(int size, void *ve_ops, void *ve_self)
{
    (void)ve_ops; (void)ve_self;
    if(size <= 0) return NULL;
    size_t len=((size_t)size+4095)&~(size_t)4095;
    int mem=-1, dma=-1, mapped=0;
    void *virt=MAP_FAILED;
    struct bridge_buffer *buf=NULL;
    struct cedar_iommu request={0};
    pthread_mutex_lock(&g_lock);
    if(g_fd<0 || g_udmabuf<0) goto fail;
    struct dma_heap_allocation_data create={.len=len,.fd_flags=O_RDWR|O_CLOEXEC};
    if(ioctl(g_udmabuf,DMA_HEAP_IOCTL_ALLOC,&create)) goto fail;
    dma=create.fd;
    virt=mmap(NULL,len,PROT_READ|PROT_WRITE,MAP_SHARED,dma,0);
    if(virt==MAP_FAILED) goto fail;
    /* Fault in pages before the cache flush ioctl. */
    memset(virt,0,len);
    request.fd=dma;
    if(ioctl(g_fd,IOCTL_GET_IOMMU_ADDR,&request)) goto fail;
    mapped=1;
    if(!request.addr) { errno=EFAULT; goto fail; }
    buf=calloc(1,sizeof(*buf));
    if(!buf) goto fail;
    buf->virt=virt;buf->size=len;buf->handle=dma;buf->dma_addr=request.addr;
    buf->next=g_buffers;g_buffers=buf;
    if(mem>=0) close(mem);
    BRIDGE_DEBUG("MemAdapter: alloc %zu at IOVA 0x%x fd=%d\n",len,request.addr,dma);
    pthread_mutex_unlock(&g_lock);
    return virt;
fail:
    perror("MemAdapter allocation");
    if(mapped) ioctl(g_fd,IOCTL_FREE_IOMMU_ADDR,&request);
    if(virt!=MAP_FAILED) munmap(virt,len);
    if(dma>=0) close(dma);
    if(mem>=0) close(mem);
    free(buf);
    pthread_mutex_unlock(&g_lock);
    return NULL;
}

static void bridge_pfree(void *virt, void *ve_ops, void *ve_self)
{
    struct bridge_buffer **cursor;

    (void)ve_ops;
    (void)ve_self;
    pthread_mutex_lock(&g_lock);
    for (cursor = &g_buffers; *cursor; cursor = &(*cursor)->next) {
        if ((*cursor)->virt == virt) {
            struct bridge_buffer *buffer = *cursor;
            *cursor = buffer->next;
            bridge_free_buffer(buffer);
            break;
        }
    }
    pthread_mutex_unlock(&g_lock);
}

static void bridge_flush_cache(void *virt, int size)
{
    (void)virt; (void)size;
    /* CPU mappings are write-combining, so no dirty cache lines exist. */
    __sync_synchronize();
}

static void *bridge_get_phyaddr(void *virt)
{
    struct bridge_buffer *buffer;
    uintptr_t offset;
    uintptr_t result = 0;

    pthread_mutex_lock(&g_lock);
    buffer = find_virt(virt);
    offset = buffer ? (uintptr_t)virt - (uintptr_t)buffer->virt : 0;
    if (buffer)
        result = (uintptr_t)(buffer->dma_addr + offset);
    pthread_mutex_unlock(&g_lock);
    return (void *)result;
}

static void *bridge_get_viraddr(void *dma_addr)
{
    struct bridge_buffer *buffer;
    uintptr_t address = (uintptr_t)dma_addr;
    uintptr_t offset;
    uintptr_t result = 0;

    pthread_mutex_lock(&g_lock);
    buffer = find_dma(address);
    offset = buffer ? address - (uintptr_t)buffer->dma_addr : 0;
    if (buffer)
        result = (uintptr_t)buffer->virt + offset;
    pthread_mutex_unlock(&g_lock);
    return (void *)result;
}

static int bridge_mem_set(void *dst, int value, size_t size) { memset(dst, value, size); return 0; }
static int bridge_mem_copy(void *dst, void *src, size_t size) { memcpy(dst, src, size); return 0; }
static int bridge_mem_read(void *dst, void *src, size_t size) { memcpy(dst, src, size); return 0; }
static int bridge_mem_write(void *dst, void *src, size_t size) { memcpy(dst, src, size); return 0; }
static int bridge_noop(void) { return 0; }
static int bridge_debug_info(char *buf, int size) { (void)buf; (void)size; return 0; }
static int bridge_fd_ptr(int fd, void *ptr) { (void)fd; (void)ptr; return -1; }
static int bridge_free_fd_ptr(int fd, unsigned long ptr) { (void)fd; (void)ptr; return -1; }
static int bridge_fd_by_vir(void *ptr) {
    pthread_mutex_lock(&g_lock); struct bridge_buffer *b=find_virt(ptr);
    int fd=b?(int)b->handle:-1; pthread_mutex_unlock(&g_lock); return fd;
}
/* Advisory capacity; allocation success is authoritative. No CMA reservation. */
static int bridge_total_size(void) { return 128 * 1024 * 1024; }
static unsigned int bridge_ve_offset(void) { return 0; }

static struct NativeVdecScMemOpsS g_memops = {
    bridge_open, bridge_open2, bridge_close, bridge_total_size, bridge_palloc, bridge_palloc,
    bridge_pfree, bridge_flush_cache, bridge_get_phyaddr, bridge_get_viraddr,
    bridge_get_phyaddr, bridge_get_viraddr, bridge_mem_set, bridge_mem_copy,
    bridge_mem_read, bridge_mem_write, bridge_noop, bridge_noop, bridge_ve_offset,
    bridge_debug_info, bridge_fd_ptr, bridge_fd_ptr, bridge_free_fd_ptr, bridge_fd_by_vir,
};

__attribute__((visibility("default"))) struct ScMemOpsS *MemAdapterGetOpsS(void)
{
    BRIDGE_DEBUG("MemAdapter: MemAdapterGetOpsS -> %p\n", (void *)&g_memops);
    return (struct ScMemOpsS *)&g_memops;
}
__attribute__((visibility("default"))) struct ScMemOpsS *SecureMemAdapterGetOpsS(void) { return NULL; }
__attribute__((visibility("default"))) struct ScMemOpsS *__GetIonMemOpsS(void) { return (struct ScMemOpsS *)&g_memops; }
__attribute__((visibility("default"))) int MemAdapterGetDramFreq(void) { return -1; }

/* Clean allocations on normal process exit, including early application errors.
 * SIGKILL cannot run userspace cleanup; stock Cedar's abort cleanup has a bug.
 */
__attribute__((destructor)) static void bridge_exit(void)
{
    while (g_refcount) bridge_close();
}
