// 只打印采集元数据及稀疏 Y 分量均值，不保存画面。
#include <AWIspApi.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define CALL(op, arg)                                                                                   \
    do {                                                                                                \
        if (ioctl(fd, op, arg) < 0) {                                                                   \
            perror(#op);                                                                                \
            goto done;                                                                                  \
        }                                                                                               \
    } while (0)
int main(int argc, char **argv) {
    if (argc != 6)
        return 2;
    int video = atoi(argv[1]), count = atoi(argv[5]);
    char node[64];
    snprintf(node, sizeof node, "/dev/video%d", video);
    int fd = open(node, O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        perror(node);
        return 1;
    }
    int rc = 1, input = 0, id = -1;
    AWIspApi *isp = NULL;
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    CALL(VIDIOC_S_INPUT, &input);
    struct v4l2_streamparm param = {
        .type = type, .parm.capture = {.capturemode = 2, .timeperframe = {1, atoi(argv[4])}}};
    CALL(VIDIOC_S_PARM, &param);
    struct v4l2_format fmt = {.type = type,
                              .fmt.pix_mp = {.width = atoi(argv[2]),
                                             .height = atoi(argv[3]),
                                             .pixelformat = V4L2_PIX_FMT_NV12,
                                             .field = V4L2_FIELD_NONE}};
    CALL(VIDIOC_S_FMT, &fmt);
    CALL(VIDIOC_G_FMT, &fmt);
    struct v4l2_pix_format_mplane *pix = &fmt.fmt.pix_mp;
    printf("# actual=%ux%u format=%08x planes=%d\n", pix->width, pix->height, pix->pixelformat,
           pix->num_planes);
    if (pix->pixelformat != V4L2_PIX_FMT_NV12)
        goto done;
    struct v4l2_requestbuffers req = {.count = 5, .type = type, .memory = V4L2_MEMORY_MMAP};
    CALL(VIDIOC_REQBUFS, &req);
    unsigned char *buf[VIDEO_MAX_FRAME];
    struct v4l2_plane planes[VIDEO_MAX_PLANES] = {};
    struct v4l2_buffer b = {
        .type = type, .memory = req.memory, .m.planes = planes, .length = pix->num_planes};
    for (int i = 0; i < req.count; i++) {
        b.index = i;
        CALL(VIDIOC_QUERYBUF, &b);
        if (planes[0].length < pix->width * pix->height)
            goto done;
        buf[i] =
            mmap(NULL, planes[0].length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, planes[0].m.mem_offset);
        if (buf[i] == MAP_FAILED)
            goto done;
        struct v4l2_exportbuffer exp = {.type = type, .index = i, .flags = O_CLOEXEC};
        if (ioctl(fd, VIDIOC_EXPBUF, &exp) == 0) {
            printf("# export %d ok\n", i);
            close(exp.fd);
        } else
            perror("EXPBUF");
        CALL(VIDIOC_QBUF, &b);
    }
    isp = CreateAWIspApi();
    if (!isp || isp->ispApiInit() < 0)
        goto done;
    int index = isp->ispGetIspId(video);
    if (index < 0 || isp->ispStart(index) < 0)
        goto done;
    id = index;
    CALL(VIDIOC_STREAMON, &type);
    puts("seq,flags,driver_us,mono_us,bytes,gain,exp_num,exp_den,mean_y");
    for (int i = 0; i < count; i++) {
        struct pollfd f = {fd, POLLIN, 0};
        if (poll(&f, 1, 2000) != 1)
            goto done;
        CALL(VIDIOC_DQBUF, &b);
        struct timespec t;
        clock_gettime(CLOCK_MONOTONIC, &t);
        unsigned num = 0, den = 0, n = 0;
        isp->ispGetIspExp(id, &num, &den);
        double sum = 0;
        for (unsigned j = 0; j < pix->width * pix->height; j += 509) {
            sum += buf[b.index][j];
            n++;
        }
        printf("%u,%u,%ld,%ld,%u,%d,%u,%u,%.2f\n", b.sequence, b.flags,
               b.timestamp.tv_sec * 1000000L + b.timestamp.tv_usec,
               t.tv_sec * 1000000L + t.tv_nsec / 1000, planes[0].bytesused, isp->ispGetIspGain(id), num,
               den, sum / n);
        CALL(VIDIOC_QBUF, &b);
    }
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
    close(fd);
    return rc;
}
