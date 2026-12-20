#pragma once
#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/dma-heap.h>
#include <linux/dma-buf.h>

#define CHECK(x)                                                                                        \
    do {                                                                                                \
        int rc_ = (x);                                                                                  \
        if (rc_) {                                                                                      \
            fprintf(stderr, "%s rc=%d at %d\n", #x, rc_, __LINE__);                                     \
            exit(1);                                                                                    \
        }                                                                                               \
    } while (0)
#define REQUIRE(x)                                                                                      \
    do {                                                                                                \
        if (!(x)) {                                                                                     \
            fprintf(stderr, "%s failed at %d\n", #x, __LINE__);                                         \
            exit(2);                                                                                    \
        }                                                                                               \
    } while (0)
static inline long stamp(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
static inline int heap_fd(const char *heap, int bytes) {
    char name[64];
    snprintf(name, sizeof name, "/dev/dma_heap/%s", heap);
    int h = open(name, O_RDWR | O_CLOEXEC);
    REQUIRE(h >= 0);
    struct dma_heap_allocation_data a = {.len = bytes, .fd_flags = O_RDWR | O_CLOEXEC};
    CHECK(ioctl(h, DMA_HEAP_IOCTL_ALLOC, &a));
    close(h);
    return a.fd;
}
static inline void cpu_access(int fd, int flags) {
    struct dma_buf_sync sync = {.flags = flags | DMA_BUF_SYNC_RW};
    CHECK(ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync));
}
