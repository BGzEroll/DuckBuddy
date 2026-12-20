#include <stdbool.h>

#include "sunxi-g2d.h"
#include "vip_lite.h"
#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#define CHECK(x)                                                                                        \
    do {                                                                                                \
        int rc = (x);                                                                                   \
        if (rc) {                                                                                       \
            fprintf(stderr, "%s return=%d ", #x, rc);                                                   \
            perror("call");                                                                             \
            exit(1);                                                                                    \
        }                                                                                               \
    } while (0)
static long ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
static int heap;
static int alloc_buf(int size) {
    struct dma_heap_allocation_data b = {.len = size, .fd_flags = O_RDWR | O_CLOEXEC};
    CHECK(ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &b));
    return b.fd;
}
static void sync_buf(int fd, int op) {
    struct dma_buf_sync s = {.flags = op | DMA_BUF_SYNC_RW};
    CHECK(ioctl(fd, DMA_BUF_IOCTL_SYNC, &s));
}
static g2d_image_enh image(int fd, int w, int h, int fmt) {
    return (g2d_image_enh){.bbuff = 1,
                           .fd = fd,
                           .width = w,
                           .height = h,
                           .clip_rect = {0, 0, w, h},
                           .format = fmt,
                           .alpha = 255,
                           .gamut = G2D_BT601};
}
int main(int argc, char **argv) {
    int g = open("/dev/g2d", O_RDWR);
    heap = open("/dev/dma_heap/reserved", O_RDWR);
    int size = 1280 * 720 * 3 / 2, a = alloc_buf(size), b = alloc_buf(640 * 360 * 4),
        c = alloc_buf(640 * 360 * 4);
    unsigned char *p = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, a, 0);
    sync_buf(a, DMA_BUF_SYNC_START);
    memset(p, 128, size);
    for (int i = 0; i < 720; i++)
        for (int j = 0; j < 1280; j++)
            p[i * 1280 + j] = j < 640 ? 48 : 208;
    sync_buf(a, DMA_BUF_SYNC_END);
    g2d_blt_h blit = {.src_image_h = image(a, 1280, 720, G2D_FORMAT_YUV420UVC_U1V1U0V0),
                      .dst_image_h = image(b, 640, 360, G2D_FORMAT_ARGB8888)};
    g2d_blt_h rot = {.flag_h = G2D_ROT_90,
                     .src_image_h = blit.dst_image_h,
                     .dst_image_h = image(c, 360, 640, G2D_FORMAT_ARGB8888)};
    unsigned char *out = mmap(NULL, 640 * 360 * 4, PROT_READ | PROT_WRITE, MAP_SHARED, c, 0);
    long t = ns();
    for (int i = 0; i < 120; i++)
        CHECK(ioctl(g, G2D_CMD_BITBLT_H, &blit));
    long t1 = ns();
    for (int i = 0; i < 120; i++)
        CHECK(ioctl(g, G2D_CMD_BITBLT_H, &rot));
    long t2 = ns();
    sync_buf(c, DMA_BUF_SYNC_START);
    int dark = out[4 * (360 * 120 + 150)], light = out[4 * (360 * 500 + 150)];
    sync_buf(c, DMA_BUF_SYNC_END);
    printf("# NV12 1280x720 -> ARGB 640x360 us=%.3f rot90_us=%.3f dark=%d light=%d\n",
           (t1 - t) / 120000., (t2 - t1) / 120000., dark, light);
    fflush(stdout);
    if (light - dark < 120)
        return 3;
    if (argc == 1)
        return 0;
    // NV12 的 Y 平面直接作为灰度 CNN 输入。分配尺寸覆盖 chroma 及硬件对齐。
    int y = alloc_buf(4096);
    blit.dst_image_h = image(y, 28, 28, G2D_FORMAT_YUV420UVC_U1V1U0V0);
    CHECK(ioctl(g, G2D_CMD_BITBLT_H, &blit));
    unsigned char *gray = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, y, 0);
    sync_buf(y, DMA_BUF_SYNC_START);
    printf("# gray=%u %u\n", gray[3], gray[24]);
    sync_buf(y, DMA_BUF_SYNC_END);
    vip_network net;
    vip_buffer ib, ob;
    CHECK(vip_init());
    CHECK(vip_create_network("build/models/cnn-uint8.nb", 0, VIP_CREATE_NETWORK_FROM_FILE, &net));
    CHECK(vip_prepare_network(net));
    vip_buffer_create_params_t q = {.num_of_dims = 4,
                                    .sizes = {28, 28, 1, 1},
                                    .data_format = VIP_BUFFER_FORMAT_UINT8,
                                    .quant_format = VIP_BUFFER_QUANTIZE_TF_ASYMM,
                                    .memory_type = VIP_BUFFER_MEMORY_TYPE_DMA_BUF};
    CHECK(vip_query_input(net, 0, VIP_BUFFER_PROP_TF_SCALE, &q.quant_data.affine.scale));
    CHECK(vip_query_input(net, 0, VIP_BUFFER_PROP_TF_ZERO_POINT, &q.quant_data.affine.zeroPoint));
    CHECK(vip_create_buffer_from_fd(&q, y, 4096, &ib));
    q.num_of_dims = 2;
    q.sizes[0] = 10;
    q.sizes[1] = 1;
    q.memory_type = VIP_BUFFER_MEMORY_TYPE_DEFAULT;
    CHECK(vip_query_output(net, 0, VIP_BUFFER_PROP_TF_SCALE, &q.quant_data.affine.scale));
    CHECK(vip_query_output(net, 0, VIP_BUFFER_PROP_TF_ZERO_POINT, &q.quant_data.affine.zeroPoint));
    CHECK(vip_create_buffer(&q, sizeof q, &ob));
    CHECK(vip_set_input(net, 0, ib));
    CHECK(vip_set_output(net, 0, ob));
    unsigned char *value = vip_map_buffer(ob);
    puts("scale_ns,infer_ns,sum");
    int count = atoi(argv[1]);
    long end = ns() - 1000000000L * count;
    for (int i = 0; count < 0 ? ns() < end : i < count; i++) {
        blit.src_image_h.clip_rect.x = (i % 2) * 640;
        blit.src_image_h.clip_rect.w = 640;
        long s = ns();
        CHECK(ioctl(g, G2D_CMD_BITBLT_H, &blit));
        long m = ns();
        CHECK(vip_run_network(net));
        CHECK(vip_flush_buffer(ob, VIP_BUFFER_OPER_TYPE_INVALIDATE));
        int sum = 0;
        for (int j = 0; j < 10; j++)
            sum += value[j];
        printf("%ld,%ld,%d\n", m - s, ns() - m, sum);
    }
    CHECK(vip_finish_network(net));
    CHECK(vip_unmap_buffer(ob));
    CHECK(vip_destroy_buffer(ib));
    CHECK(vip_destroy_buffer(ob));
    CHECK(vip_destroy_network(net));
    CHECK(vip_destroy());
}
