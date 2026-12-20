// CAM2 → G2D → NEON 或 OpenCL → VIP9000。OpenCL 路径显式读写。
#define CL_TARGET_OPENCL_VERSION 300
#include <CL/cl.h>
#include <arm_neon.h>
#include <pthread.h>
#include <semaphore.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <fcntl.h>
#include <math.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include "sunxi-g2d.h"
#include <vip_lite.h>
#include "detect.h"
#include "../next/nms.h"
#include "../next/gpu/vkc.h"
static Compute vk;
static Storage nv_in, planar_out;
static int use_vk;

#define OK(op)                                                                                          \
    do {                                                                                                \
        int rc = (op);                                                                                  \
        if (rc) {                                                                                       \
            fprintf(stderr, "%s: %d\n", #op, rc);                                                       \
            return -1;                                                                                  \
        }                                                                                               \
    } while (0)
static long us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000L + t.tv_nsec / 1000;
}
enum {
    side = 640,
    crop_h = 360,
    image_len = (side * crop_h * 3 / 2 + 4095) & ~4095,
    tensor_len = side * side * 3
};
static int g, scaled, tensor;
static g2d_blt_h blit;
static cl_command_queue queue;
static cl_context context;
static cl_kernel kernel;
static cl_mem input, output;
static unsigned char *yuv, *rgb;
static int use_cl;
static int access_buf(int fd, int flags) {
    struct dma_buf_sync sync = {.flags = flags};
    return ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
}
static vip_network net;
static vip_buffer ib, ob[3];
static float *scores[3];
static struct box boxes[25200];
static long started;
static FILE *logfile;
static int frame;
static int overlap, status;
static pthread_t waiter;
static sem_t pending, finished;
static struct timing *job;
static int detect_wait(struct timing *t);

static void *complete(void *unused) {
    for (;;) {
        sem_wait(&pending);
        if (!job)
            return NULL;
        status = detect_wait(job);
        sem_post(&finished);
    }
}
// 同一时刻至多一笔推理。G2D 写缩小图可与上一帧 NPU 并发，写 RGB 前必须归还张量。
int detect_join(void) {
    if (!job)
        return 0;
    if (overlap)
        sem_wait(&finished);
    else
        status = detect_wait(job);
    job = NULL;
    return status;
}

static int alloc(int heap, int n) {
    struct dma_heap_allocation_data b = {.len = n, .fd_flags = O_RDWR | O_CLOEXEC};
    OK(ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &b));
    return b.fd;
}
static g2d_image_enh nv12(int fd, int w, int h) {
    return (g2d_image_enh){.bbuff = 1,
                           .fd = fd,
                           .width = w,
                           .height = h,
                           .clip_rect = {0, 0, w, h},
                           .format = G2D_FORMAT_YUV420UVC_U1V1U0V0,
                           .alpha = 255,
                           .gamut = G2D_BT601};
}
// 16:9 保持比例，上下留灰。参考值按 BT.601 视频范围计算。
static const char *src =
    "kernel void planar(global const uchar *im,global uchar *rgb){"
    "int x=get_global_id(0),i=x+640*get_global_id(1),y=(int)get_global_id(1)-140; float3 "
    "c=(float3)(114);"
    "if(y>=0 && y<360){int uv=640*360+(y/2)*640+(x&~1);"
    "float l=1.164384f*(im[y*640+x]-16),u=im[uv]-128,v=im[uv+1]-128;"
    "c=(float3)(l+1.596027f*v,l-.391762f*u-.812968f*v,l+2.017232f*u);}"
    "uchar3 q=convert_uchar3_sat_rte(c);rgb[i]=q.x;rgb[i+409600]=q.y;rgb[i+819200]=q.z;}";
static int gpu_init(void) {
    cl_platform_id p;
    cl_device_id dev;
    int e;
    OK(clGetPlatformIDs(1, &p, NULL));
    OK(clGetDeviceIDs(p, CL_DEVICE_TYPE_GPU, 1, &dev, NULL));
    context = clCreateContext(NULL, 1, &dev, NULL, NULL, &e);
    OK(e);
    queue = clCreateCommandQueueWithProperties(context, dev, NULL, &e);
    OK(e);
    cl_program pr = clCreateProgramWithSource(context, 1, &src, NULL, &e);
    OK(e);
    OK(clBuildProgram(pr, 1, &dev, "", NULL, NULL));
    kernel = clCreateKernel(pr, "planar", &e);
    OK(e);
    clReleaseProgram(pr);
    input = clCreateBuffer(context, CL_MEM_READ_ONLY, image_len, NULL, &e);
    OK(e);
    output = clCreateBuffer(context, CL_MEM_READ_WRITE, tensor_len, NULL, &e);
    OK(e);
    OK(clSetKernelArg(kernel, 0, sizeof input, &input));
    OK(clSetKernelArg(kernel, 1, sizeof output, &output));
    return 0;
}
static int bind_tensor(unsigned i, int in) {
    vip_buffer_create_params_t q = {0};
#define QUERY(key, dst) OK((in ? vip_query_input : vip_query_output)(net, i, VIP_BUFFER_PROP_##key, dst))
    QUERY(NUM_OF_DIMENSION, &q.num_of_dims);
    QUERY(SIZES_OF_DIMENSION, q.sizes);
    QUERY(DATA_FORMAT, &q.data_format);
    QUERY(QUANT_FORMAT, &q.quant_format);
    if (in) {
        if (q.data_format != VIP_BUFFER_FORMAT_UINT8 || q.sizes[0] != 640 || q.sizes[1] != 640 ||
            q.sizes[2] != 3)
            return -1;
        QUERY(TF_SCALE, &q.quant_data.affine.scale);
        QUERY(TF_ZERO_POINT, &q.quant_data.affine.zeroPoint);
        q.memory_type = VIP_BUFFER_MEMORY_TYPE_DMA_BUF;
        OK(vip_create_buffer_from_fd(&q, tensor, tensor_len, &ib));
        OK(vip_set_input(net, 0, ib));
    } else {
        if (q.data_format != VIP_BUFFER_FORMAT_FP32 || q.sizes[0] != 85 || q.sizes[1] != (80u >> i) ||
            q.sizes[2] != (80u >> i) || q.sizes[3] != 3)
            return -1;
        OK(vip_create_buffer_cache(&q, sizeof q, &ob[i]));
        OK(vip_set_output(net, i, ob[i]));
    }
    return 0;
}
int detect_open(int w, int h, FILE *report, int gpu, int pipeline) {
    if (w * 9 != h * 16)
        return -1;
    logfile = report;
    g = open("/dev/g2d", O_RDWR);
    int heap = open("/dev/dma_heap/system", O_RDWR);
    scaled = alloc(heap, image_len);
    tensor = alloc(heap, tensor_len);
    close(heap);
    if (g < 0 || scaled < 0 || tensor < 0)
        return -1;
    blit.src_image_h = nv12(-1, w, h);
    blit.dst_image_h = nv12(scaled, side, crop_h);
    yuv = mmap(NULL, image_len, PROT_READ, MAP_SHARED, scaled, 0);
    rgb = mmap(NULL, tensor_len, PROT_READ | PROT_WRITE, MAP_SHARED, tensor, 0);
    if (yuv == MAP_FAILED || rgb == MAP_FAILED)
        return -1;
    OK(access_buf(tensor, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE));
    memset(rgb, 114, tensor_len);
    OK(access_buf(tensor, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE));
    use_vk = gpu == 2;
    if (use_vk) {
        vk_start(&vk);
        vk_shader(&vk, "next/planar.spv");
        vk_storage(&vk, &nv_in, image_len, scaled);
        vk_storage(&vk, &planar_out, tensor_len, tensor);
        vk_record(&vk, &nv_in, &planar_out, 5, 90, 1);
    }
    use_cl = gpu == 1;
    if (use_cl)
        OK(gpu_init());
    OK(vip_init());
    OK(vip_create_network("/opt/yolov5/model/yolov5.nb", 0, VIP_CREATE_NETWORK_FROM_FILE, &net));
    OK(vip_prepare_network(net));
    OK(bind_tensor(0, 1));
    for (int i = 0; i < 3; i++)
        OK(bind_tensor(i, 0));
    for (int i = 0; i < 3; i++) {
        scores[i] = vip_map_buffer(ob[i]);
        if (!scores[i])
            return -1;
    }
    overlap = pipeline;
    if (overlap) {
        OK(sem_init(&pending, 0, 0));
        OK(sem_init(&finished, 0, 0));
        OK(pthread_create(&waiter, NULL, complete, NULL));
    }
    return 0;
}

static int compare(void) {
    // 只核验一帧，不输出图像或分类信息
    int worst = 0, lo = 255, hi = 0;
    for (int i = 0; i < side * side; i += 173) {
        int x = i % 640, y = i / 640 - 140;
        float ref[3] = {114, 114, 114};
        if (y >= 0 && y < 360) {
            int uv = 640 * 360 + (y / 2) * 640 + (x & ~1);
            float l = 1.164384f * (yuv[y * 640 + x] - 16), u = yuv[uv] - 128, v = yuv[uv + 1] - 128;
            ref[0] = l + 1.596027f * v;
            ref[1] = l - .391762f * u - .812968f * v;
            ref[2] = l + 2.017232f * u;
            lo = fmin(lo, yuv[y * 640 + x]);
            hi = fmax(hi, yuv[y * 640 + x]);
        }
        for (int j = 0; j < 3; j++)
            worst =
                fmax(worst, abs((int)lrintf(fminf(255, fmaxf(0, ref[j]))) - rgb[i + j * side * side]));
    }
    fprintf(logfile, "# planar_max_error=%d scaled_range=%d\n", worst, hi - lo);
    return worst <= 1 && hi > lo ? 0 : -1;
}

// 两行共用一行 UV，定点系数按 2^8 缩放，直接写三个连续的 NPU 输入平面。
static inline int16x8_t shift8(uint8x8_t x, int z) {
    return vreinterpretq_s16_u16(vsubl_u8(x, vdup_n_u8(z)));
}
static inline uint8x8_t convert(int16x8_t y, int16x8_t u, int16x8_t v, int cu, int cv) {
    int32x4_t a = vmull_n_s16(vget_low_s16(y), 298), b = vmull_n_s16(vget_high_s16(y), 298);
    a = vmlal_n_s16(a, vget_low_s16(u), cu);
    b = vmlal_n_s16(b, vget_high_s16(u), cu);
    a = vmlal_n_s16(a, vget_low_s16(v), cv);
    b = vmlal_n_s16(b, vget_high_s16(v), cv);
    return vqmovun_s16(vcombine_s16(vrshrn_n_s32(a, 8), vrshrn_n_s32(b, 8)));
}
static void planar(void) {
    for (int y = 0; y < crop_h; y += 2)
        for (int x = 0; x < side; x += 16) {
            uint8x8x2_t uv = vld2_u8(yuv + side * crop_h + side * (y / 2) + x);
            uint8x8x2_t uu = vzip_u8(uv.val[0], uv.val[0]), vv = vzip_u8(uv.val[1], uv.val[1]);
            for (int part = 0; part < 2; part++) {
                int16x8_t u = shift8(uu.val[part], 128), v = shift8(vv.val[part], 128);
                for (int row = 0; row < 2; row++) {
                    int i = (y + row) * side + x + 8 * part;
                    int16x8_t l = shift8(vld1_u8(yuv + i), 16);
                    unsigned char *p = rgb + 140 * side + i;
                    vst1_u8(p, convert(l, u, v, 0, 409));
                    vst1_u8(p + side * side, convert(l, u, v, -100, -208));
                    vst1_u8(p + 2 * side * side, convert(l, u, v, 516, 0));
                }
            }
        }
}
int detect_start(int fd, struct timing *t) {
    blit.src_image_h.fd = fd;
    long a = us();
    OK(ioctl(g, G2D_CMD_BITBLT_H, &blit));
    long b = us();
    OK(detect_join());
    long c = us();
    int verify = ++frame == 12 || frame % 300 == 0;
    if (use_vk)
        vk_run(&vk);
    if (!use_vk || verify) {
        OK(access_buf(scaled, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ));
        OK(access_buf(tensor, DMA_BUF_SYNC_START | DMA_BUF_SYNC_RW));
        if (use_cl) {
            size_t shape[] = {side, side}, tile[] = {16, 8};
            OK(clEnqueueWriteBuffer(queue, input, CL_TRUE, 0, image_len, yuv, 0, NULL, NULL));
            OK(clEnqueueNDRangeKernel(queue, kernel, 2, NULL, shape, tile, 0, NULL, NULL));
            OK(clEnqueueReadBuffer(queue, output, CL_TRUE, 0, tensor_len, rgb, 0, NULL, NULL));
        } else if (!use_vk)
            planar();
        if (verify)
            OK(compare());
        OK(access_buf(tensor, DMA_BUF_SYNC_END | DMA_BUF_SYNC_RW));
        OK(access_buf(scaled, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ));
    }
    t->scale_us = b - a;
    t->rgb_us = us() - c;
    started = us();
    OK(vip_trigger_network(net));
    job = t;
    if (overlap)
        sem_post(&pending);
    return 0;
}
static int detect_wait(struct timing *t) {
    OK(vip_wait_network(net));
    t->vip_us = us() - started;
    vip_inference_profile_t stats;
    OK(vip_query_network(net, VIP_NETWORK_PROP_PROFILING, &stats));
    t->hw_us = stats.inference_time;
    t->cycles = stats.total_cycle;
    long begin = us();
    for (int i = 0; i < 3; i++)
        OK(vip_flush_buffer(ob[i], VIP_BUFFER_OPER_TYPE_INVALIDATE));
    t->kept = yolo_boxes(scores, boxes, &t->proposed);
    t->post_us = us() - begin;
    for (int i = 0; i < 6400; i += 64)
        t->score_mean += scores[0][i * 85 + 4] / 100.;
    t->done_us = us();
    return isfinite(t->score_mean) ? 0 : -1;
}
void detect_close(void) {
    detect_join();
    if (overlap) {
        sem_post(&pending);
        pthread_join(waiter, NULL);
        sem_destroy(&pending);
        sem_destroy(&finished);
    }
    vip_finish_network(net);
    for (int i = 0; i < 3; i++)
        vip_unmap_buffer(ob[i]);
    vip_destroy_buffer(ib);
    for (int i = 0; i < 3; i++)
        vip_destroy_buffer(ob[i]);
    vip_destroy_network(net);
    vip_destroy();
    munmap(yuv, image_len);
    munmap(rgb, tensor_len);
    if (use_cl) {
        clReleaseMemObject(input);
        clReleaseMemObject(output);
        clReleaseKernel(kernel);
        clReleaseCommandQueue(queue);
        clReleaseContext(context);
    }
    if (use_vk) {
        vk_drop(&vk, &nv_in);
        vk_drop(&vk, &planar_out);
        vk_end(&vk);
    }
    close(g);
    close(scaled);
    close(tensor);
}
