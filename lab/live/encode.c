// 单路同步使用 CedarC。帧数据只在内存中传递，最后一个 IDR 用独立解码器核对。
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <linux/videodev2.h>
#include <memoryAdapter.h>
#include <vencoder.h>
#include <libavcodec/avcodec.h>
#include "encode.h"
#include "../next/gpu/overlay.h"

#define TRY(call)                                                                                       \
    do {                                                                                                \
        int err = (call);                                                                               \
        if (err) {                                                                                      \
            fprintf(stderr, "%s: %d\n", #call, err);                                                    \
            return -1;                                                                                  \
        }                                                                                               \
    } while (0)
static VideoEncoder *ve;
static struct user_iommu_param buffers[VIDEO_MAX_FRAME];
static int nbuf, width, height, h265, grid;
static struct ScMemOpsS *mem;
static VencHeaderData headers;
static AVPacket *idr;

int encode_open(int w, int h, int fps, const int *fds, int count, FILE *log, int hevc, int overlay) {
    grid = overlay;
    h265 = hevc;
    width = w;
    height = h;
    mem = MemAdapterGetOpsS();
    TRY(CdcMemOpen(mem));
    ve = VideoEncCreate(hevc ? VENC_CODEC_H265 : VENC_CODEC_H264);
    if (!ve)
        return -1;
    VencBaseConfig cfg = {.nFrameNumInGroup = 1,
                          .nInputWidth = w,
                          .nInputHeight = h,
                          .nStride = w,
                          .nDstWidth = w,
                          .nDstHeight = h,
                          .eInputFormat = VENC_PIXEL_YUV420SP,
                          .memops = mem};
    VencH264Param opt = {
        .sProfileLevel = {VENC_H264ProfileHigh, VENC_H264Level51},
        .bEntropyCodingCABAC = 1,
        .sQPRange = {.nMinqp = 12, .nMaxqp = 45, .nMinPqp = 12, .nMaxPqp = 45, .nQpInit = 28},
        .nBitrate = 4000000,
        .nFramerate = fps,
        .nMaxKeyInterval = fps};
    if (hevc) {
        VencH265Param param = {.idr_period = fps,
                               .sProfileLevel = {VENC_H265ProfileMain, VENC_H265Level51},
                               .sQPRange = opt.sQPRange,
                               .nFramerate = fps,
                               .nBitrate = opt.nBitrate,
                               .nIntraPeriod = fps,
                               .nGopSize = fps,
                               .nQPInit = 28};
        TRY(VideoEncSetParameter(ve, VENC_IndexParamH265Param, &param));
    } else
        TRY(VideoEncSetParameter(ve, VENC_IndexParamH264Param, &opt));
    TRY(VideoEncInit(ve, &cfg));
    TRY(VideoEncGetParameter(ve, hevc ? VENC_IndexParamH265Header : VENC_IndexParamH264SPSPPS,
                             &headers));
    for (int i = 0; i < count; i++) {
        buffers[i].fd = fds[i];
        VideoEncoderGetVeIommuAddr(ve, &buffers[i]);
        if (!buffers[i].iommu_addr) {
            fprintf(stderr, "no VE mapping for buffer %d\n", i);
            return -1;
        }
        ++nbuf;
    }
    fprintf(log, "# VE mapped=%d headers=%d\n", nbuf, headers.nLength);
    return 0;
}

static void save_idr(VencOutputBuffer *out) {
    if (grid)
        save_depth();
    if (!idr)
        idr = av_packet_alloc();
    av_packet_unref(idr);
    av_new_packet(idr, headers.nLength + out->nSize0 + out->nSize1);
    memcpy(idr->data, headers.pBuffer, headers.nLength);
    memcpy(idr->data + headers.nLength, out->pData0, out->nSize0);
    if (out->nSize1)
        memcpy(idr->data + headers.nLength + out->nSize0, out->pData1, out->nSize1);
}
static int check_idr(FILE *log) {
    const AVCodec *codec = avcodec_find_decoder(h265 ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264);
    AVCodecContext *ctx = avcodec_alloc_context3(codec);
    AVFrame *f = av_frame_alloc();
    TRY(avcodec_open2(ctx, codec, NULL));
    TRY(avcodec_send_packet(ctx, idr));
    avcodec_send_packet(ctx, NULL);
    TRY(avcodec_receive_frame(ctx, f));
    fprintf(log, "# decode_error=%d pix_fmt=%d\n", f->decode_error_flags, f->format);
    int ok = f->width == width && f->height == height && !f->decode_error_flags;
    if (grid && ok)
        ok = check_depth(log, f->data[0], f->linesize[0]);
    int zero = 0;
    for (int k = 1; k <= 2; k++)
        for (int i = height / 2 - 8; i < height / 2; i++)
            for (int j = 0; j < width / 2; j++)
                zero += f->data[k][i * f->linesize[k] + j] < 5;
    fprintf(log, "# decoded=%dx%d chroma_tail_lt5_pct=%.4f\n", f->width, f->height,
            100. * zero / (8 * width));
    av_frame_free(&f);
    avcodec_free_context(&ctx);
    return ok ? 0 : -1;
}
int encode_frame(unsigned index, long pts) {
    // 本版库 nShareBufFd>0 时会按 16 行上取整计算 UV，改由 VE 映射并显式给出平面地址。
    uintptr_t addr = buffers[index].iommu_addr;
    VencInputBuffer in = {.nID = index,
                          .nPts = pts,
                          .pAddrPhyY = (void *)addr,
                          .pAddrPhyC = (void *)(addr + width * height),
                          .nWidth = width,
                          .nHeight = height,
                          .nShareBufFd = -1};
    TRY(AddOneInputBuffer(ve, &in));
    TRY(VideoEncodeOneFrame(ve));
    TRY(AlreadyUsedInputBuffer(ve, &in));
    VencOutputBuffer out = {0};
    TRY(GetOneBitstreamFrame(ve, &out));
    int size = out.nSize0 + out.nSize1;
    if (out.nFlag & VENC_BUFFERFLAG_KEYFRAME)
        save_idr(&out);
    TRY(FreeOneBitStreamFrame(ve, &out));
    return size;
}
int encode_close(FILE *log) {
    if (!ve)
        return -1;
    int status = idr ? check_idr(log) : -1;
    av_packet_free(&idr);
    for (int i = 0; i < nbuf; i++)
        VideoEncoderFreeVeIommuAddr(ve, &buffers[i]);
    VideoEncDestroy(ve);
    CdcMemClose(mem);
    return status;
}
