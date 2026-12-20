// 只打印采集元数据及稀疏 Y 分量均值，不保存画面。
#include <AWIspApi.h>
#include "live/encode.h"
#include "live/detect.h"
#include "next/gpu/overlay.h"
#include <fcntl.h>

#include <math.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static long micros(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000L + t.tv_nsec / 1000;
}
struct sample {
    char capture[256];
    long encoded;
    struct timing t;
};
static void emit(FILE *f, const struct sample *s) {
    const struct timing *t = &s->t;
    fprintf(f, "%s,%ld,%ld,%ld,%ld,%u,%u,%.7g,%ld,%ld,%ld,%d,%d\n", s->capture,
            t->done_us > s->encoded ? t->done_us : s->encoded, t->scale_us, t->rgb_us, t->vip_us,
            t->hw_us, t->cycles, t->score_mean, s->encoded, t->done_us, t->post_us, t->proposed,
            t->kept);
}
#define CALL(op, arg)                                                                                   \
    do {                                                                                                \
        if (ioctl(fd, op, arg) < 0) {                                                                   \
            perror(#op);                                                                                \
            goto done;                                                                                  \
        }                                                                                               \
    } while (0)
int main(int argc, char **argv) {
    if (argc < 6 || atoi(argv[5]) <= 0)
        return 2;
    FILE *report = fdopen(dup(STDOUT_FILENO), "w");
    dup2(STDERR_FILENO, STDOUT_FILENO);
    int detector = argc > 8 && strstr(argv[8], "yolo"), initialized = 0;
    int overlap = detector && strstr(argv[8], "pipe");
    int hevc = argc > 8 && strstr(argv[8], "hevc");
    int encode = hevc || (argc > 8 && strstr(argv[8], "avc"));
    int grid = encode && strstr(argv[8], "grid");
    int display = -1;
    int fixed = argc > 6 ? atoi(argv[6]) : 0;
    unsigned fmtid = argc > 7 && !strcmp(argv[7], "nv21") ? V4L2_PIX_FMT_NV21 : V4L2_PIX_FMT_NV12;
    int video = atoi(argv[1]), count = atoi(argv[5]);
    char node[64];
    snprintf(node, sizeof node, "/dev/video%d", video);
    int fd = open(node, O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        perror(node);
        return 1;
    }
    struct sample rows[2] = {0};
    int rc = 1, input = 0, id = -1;
    unsigned char *buf[VIDEO_MAX_FRAME] = {0};
    unsigned mapped[VIDEO_MAX_FRAME];
    int dma[VIDEO_MAX_FRAME];
    for (unsigned i = 0; i < VIDEO_MAX_FRAME; i++)
        dma[i] = -1;
    AWIspApi *isp = NULL;
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    CALL(VIDIOC_S_INPUT, &input);
    struct v4l2_fmtdesc desc = {.type = type};
    while (ioctl(fd, VIDIOC_ENUM_FMT, &desc) == 0) {
        fprintf(report, "# enum %.4s\n", (char *)&desc.pixelformat);
        ++desc.index;
    }
    struct v4l2_streamparm param = {
        .type = type, .parm.capture = {.capturemode = 2, .timeperframe = {1, atoi(argv[4])}}};
    CALL(VIDIOC_S_PARM, &param);
    struct v4l2_format fmt = {.type = type,
                              .fmt.pix_mp = {.width = atoi(argv[2]),
                                             .height = atoi(argv[3]),
                                             .pixelformat = fmtid,
                                             .field = V4L2_FIELD_NONE}};
    CALL(VIDIOC_S_FMT, &fmt);
    CALL(VIDIOC_G_FMT, &fmt);
    struct v4l2_pix_format_mplane *pix = &fmt.fmt.pix_mp;
    fprintf(report, "# actual=%ux%u format=%08x planes=%d\n", pix->width, pix->height, pix->pixelformat,
            pix->num_planes);
    if (pix->pixelformat != fmtid || pix->num_planes != 1)
        goto done;
    struct v4l2_requestbuffers req = {.count = 5, .type = type, .memory = V4L2_MEMORY_MMAP};
    CALL(VIDIOC_REQBUFS, &req);
    unsigned ysize = pix->width * pix->height;
    struct v4l2_plane planes[VIDEO_MAX_PLANES] = {};
    struct v4l2_buffer b = {
        .type = type, .memory = req.memory, .m.planes = planes, .length = pix->num_planes};
    for (int i = 0; i < req.count; i++) {
        b.index = i;
        CALL(VIDIOC_QUERYBUF, &b);
        mapped[i] = planes[0].length;
        if (mapped[i] < ysize * 3 / 2 || pix->height < 16 || pix->width % 16)
            goto done;
        buf[i] =
            mmap(NULL, planes[0].length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, planes[0].m.mem_offset);
        if (buf[i] == MAP_FAILED)
            goto done;
        struct v4l2_exportbuffer exp = {.type = type, .index = i, .flags = O_CLOEXEC};
        if (ioctl(fd, VIDIOC_EXPBUF, &exp) == 0) {
            fprintf(report, "# export %d length=%u\n", i, mapped[i]);
            dma[i] = exp.fd;
        } else {
            perror("EXPBUF");
            if (encode || detector)
                goto done;
        }
        CALL(VIDIOC_QBUF, &b);
    }
    fprintf(report, "# request=%dx%d fps=%s lock=%d mode=%s\n", atoi(argv[2]), atoi(argv[3]), argv[4],
            fixed, argc > 8 ? argv[8] : "capture");
    if (grid) {
        if (pix->width != 1920 || pix->height != 1080 || fmtid != V4L2_PIX_FMT_NV12)
            goto done;
        display = overlay_open(dma, req.count);
    }
    if (encode && (fmtid != V4L2_PIX_FMT_NV12 ||
                   encode_open(pix->width, pix->height, atoi(argv[4]), grid ? &display : dma,
                               grid ? 1 : req.count, report, hevc, grid)))
        goto done;
    if (detector) {
        if (fmtid != V4L2_PIX_FMT_NV12 ||
            detect_open(pix->width, pix->height, report,
                        strstr(argv[8], "vk") ? 2 : strstr(argv[8], "cl") != NULL, overlap))
            goto done;
        initialized = 1;
    }
    isp = CreateAWIspApi();
    if (!isp || isp->ispApiInit() < 0)
        goto done;
    int index = isp->ispGetIspId(video);
    if (index < 0 || isp->ispStart(index) < 0)
        goto done;
    id = index;
    CALL(VIDIOC_STREAMON, &type);
    if (fixed)
        fprintf(report, "# ispSetFpsRanage(%d)=%d\n", fixed, isp->ispSetFpsRanage(id, fixed));
    fprintf(report,
            "seq,flags,driver_us,mono_us,bytes,gain,exp_num,exp_den,mean_y,sd_y,black_pct,white_"
            "pct,uv_start,uv_end,padding,zero_uv,zero_old,avc_bytes,enc_us,finish_us,scale_us,"
            "rgb_us,vip_us,hw_us,cycles,score_mean,encoded_us,vip_done_us,post_us,proposed,kept\n");
    struct timespec first, cpu;
    clock_gettime(CLOCK_MONOTONIC, &first);
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &cpu);
    for (int i = 0; i < count; i++) {
        struct pollfd f = {fd, POLLIN, 0};
        if (poll(&f, 1, 2000) != 1)
            goto done;
        CALL(VIDIOC_DQBUF, &b);
        struct timespec t;
        clock_gettime(CLOCK_MONOTONIC, &t);
        unsigned num = 0, den = 0, n = 0;
        isp->ispGetIspExp(id, &num, &den);
        const unsigned char *y = buf[b.index], *uv = y + ysize;
        double sum = 0, ss = 0;
        unsigned black = 0, white = 0;
        for (unsigned j = 0; j < ysize; j += 4093) {
            unsigned v = y[j];
            sum += v;
            ss += v * v;
            black += v < 18;
            white += v > 234;
            n++;
        }
        // BSP 的 NV12 色度平面紧接有效 Y 像素。另行统计旧偏移会读到的填充区。
        unsigned extra = ((16 - pix->height % 16) % 16) * pix->width;
        unsigned end = ysize / 2, span = extra ? extra : pix->width * 4;
        double top = 0, last = 0, pad = 0;
        unsigned zero = 0, old = 0;
        int padded = extra && mapped[b.index] >= ysize + end + extra;
        for (unsigned j = 0; j < span; j += 17) {
            top += uv[j];
            last += uv[end - span + j];
            zero += uv[end - span + j] == 0;
            if (padded) {
                pad += uv[end + j];
                old += uv[end + j] == 0;
            }
        }
        double samples = (span + 16) / 17;
        struct sample *row = &rows[i % 2];
        row->t = (struct timing){0};
        if (detector && detect_start(dma[b.index], &row->t))
            goto done;
        if (i)
            emit(report, &rows[(i - 1) % 2]);
        long begin = micros();
        if (grid)
            compose(b.index, y, b.timestamp.tv_sec * 1000000L + b.timestamp.tv_usec, report);
        int bytes = encode ? encode_frame(grid ? 0 : b.index,
                                          b.timestamp.tv_sec * 1000000L + b.timestamp.tv_usec)
                           : 0;
        if (encode && bytes <= 0)
            goto done;
        long end_enc = micros();
        row->encoded = end_enc;
        if (detector && !overlap && detect_join())
            goto done;
        snprintf(row->capture, sizeof row->capture,
                 "%u,%u,%ld,%ld,%u,%d,%u,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%ld",
                 b.sequence, b.flags, b.timestamp.tv_sec * 1000000L + b.timestamp.tv_usec,
                 t.tv_sec * 1000000L + t.tv_nsec / 1000, planes[0].bytesused, isp->ispGetIspGain(id),
                 num, den, sum / n, sqrt(ss / n - sum * sum / n / n), 100. * black / n, 100. * white / n,
                 top / samples, last / samples, padded ? pad / samples : -1., 100. * zero / samples,
                 padded ? 100. * old / samples : -1., bytes, end_enc - begin);
        CALL(VIDIOC_QBUF, &b);
    }
    if (detector && detect_join())
        goto done;
    if (count > 0)
        emit(report, &rows[(count - 1) % 2]);
    struct timespec stop, used;
    clock_gettime(CLOCK_MONOTONIC, &stop);
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &used);
    fprintf(report, "# wall_ns=%ld cpu_ns=%ld\n",
            (stop.tv_sec - first.tv_sec) * 1000000000L + stop.tv_nsec - first.tv_nsec,
            (used.tv_sec - cpu.tv_sec) * 1000000000L + used.tv_nsec - cpu.tv_nsec);
    rc = 0;
done:
    if (id >= 0) {
        ioctl(fd, VIDIOC_STREAMOFF, &type);
        isp->ispStop(id);
        isp->ispWaitToExit(id);
    }
    if (isp) {
        isp->ispApiUnInit();
        DestroyAWIspApi(isp);
    }
    if (initialized)
        detect_close();
    if (encode && encode_close(report))
        rc = 1;
    for (int i = 0; i < VIDEO_MAX_FRAME; i++) {
        if (dma[i] >= 0)
            close(dma[i]);
        if (buf[i] && buf[i] != MAP_FAILED)
            munmap(buf[i], mapped[i]);
    }
    if (display >= 0)
        overlay_close();
    fclose(report);
    close(fd);
    return rc;
}
