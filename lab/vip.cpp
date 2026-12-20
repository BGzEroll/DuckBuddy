#include "infer.h"
#include "next/nms.h"
#include <cstdint>
#include <cstring>
#include <vip_lite.h>
#define OK(x)                                                                                           \
    do {                                                                                                \
        auto rc = (x);                                                                                  \
        if (rc) {                                                                                       \
            fprintf(stderr, "%s = %d\n", #x, rc);                                                       \
            exit(1);                                                                                    \
        }                                                                                               \
    } while (0)
struct Tensor {
    vip_buffer buf;
    vip_buffer_create_params_t p{};
    unsigned n = 1;
    float scale = 1;
    int zero = 0;
    void *ptr;
    Tensor(vip_network net, bool input, int i) {
        auto query = input ? vip_query_input : vip_query_output;
        OK(query(net, i, VIP_BUFFER_PROP_NUM_OF_DIMENSION, &p.num_of_dims));
        OK(query(net, i, VIP_BUFFER_PROP_SIZES_OF_DIMENSION, p.sizes));
        OK(query(net, i, VIP_BUFFER_PROP_DATA_FORMAT, &p.data_format));
        OK(query(net, i, VIP_BUFFER_PROP_QUANT_FORMAT, &p.quant_format));
        if (p.quant_format == VIP_BUFFER_QUANTIZE_TF_ASYMM) {
            OK(query(net, i, VIP_BUFFER_PROP_TF_SCALE, &p.quant_data.affine.scale));
            OK(query(net, i, VIP_BUFFER_PROP_TF_ZERO_POINT, &p.quant_data.affine.zeroPoint));
            scale = p.quant_data.affine.scale;
            zero = p.quant_data.affine.zeroPoint;
        } else if (p.quant_format == VIP_BUFFER_QUANTIZE_DYNAMIC_FIXED_POINT) {
            OK(query(net, i, VIP_BUFFER_PROP_FIXED_POINT_POS, &p.quant_data.dfp.fixed_point_pos));
            scale = ldexpf(1, -p.quant_data.dfp.fixed_point_pos);
        }
        printf("# %s %d format=%d scale=%g zero=%d dims", input ? "in" : "out", i, p.data_format, scale,
               zero);
        for (unsigned j = 0; j < p.num_of_dims; j++) {
            printf(" %d", p.sizes[j]);
            n *= p.sizes[j];
        }
        puts("");
        OK(vip_create_buffer(&p, sizeof p, &buf));
        ptr = vip_map_buffer(buf);
        OK((input ? vip_set_input : vip_set_output)(net, i, buf));
    }
    void set(const float *x) {
        for (unsigned j = 0; j < n; j++) {
            float q = x[j] / scale + zero;
            switch (p.data_format) {
            case VIP_BUFFER_FORMAT_UINT8:
                ((uint8_t *)ptr)[j] = std::clamp(lroundf(q), 0L, 255L);
                break;
            case VIP_BUFFER_FORMAT_INT16:
                ((int16_t *)ptr)[j] = std::clamp(lroundf(q), -32768L, 32767L);
                break;
            case VIP_BUFFER_FORMAT_FP16:
                ((__fp16 *)ptr)[j] = x[j];
                break;
            case VIP_BUFFER_FORMAT_FP32:
                ((float *)ptr)[j] = x[j];
                break;
            default:
                exit(4);
            }
        }
    }
    float get(unsigned j) const {
        switch (p.data_format) {
        case VIP_BUFFER_FORMAT_UINT8:
            return (((uint8_t *)ptr)[j] - zero) * scale;
        case VIP_BUFFER_FORMAT_INT16:
            return ((int16_t *)ptr)[j] * scale;
        case VIP_BUFFER_FORMAT_FP16:
            return ((__fp16 *)ptr)[j];
        case VIP_BUFFER_FORMAT_FP32:
            return ((float *)ptr)[j];
        default:
            exit(4);
        }
    }
    void close() {
        OK(vip_unmap_buffer(buf));
        OK(vip_destroy_buffer(buf));
    }
};
int main(int argc, char **v) {
    if (argc != 5 && argc != 6)
        return 2;
    vip_network net;
    OK(vip_init());
    OK(vip_create_network(v[1], 0, VIP_CREATE_NETWORK_FROM_FILE, &net));
    OK(vip_prepare_network(net));
    unsigned ni, no;
    OK(vip_query_network(net, VIP_NETWORK_PROP_INPUT_COUNT, &ni));
    OK(vip_query_network(net, VIP_NETWORK_PROP_OUTPUT_COUNT, &no));
    if (ni != 1 || !no)
        return 2;
    Tensor in(net, true, 0);
    std::vector<Tensor> out;
    for (unsigned i = 0; i < no; i++)
        out.emplace_back(net, false, i);
    bool synthetic = v[2][0] == '-';
    unsigned n = in.n, m = out[0].n;
    Samples samples(v[2], synthetic ? 0 : n, synthetic ? 0 : m);
    bool test_nms = !strcmp(v[2], "--dog");
    if (synthetic) {
        if (test_nms) {
            if (no != 3 || n != 640 * 640 * 3 || in.p.data_format != VIP_BUFFER_FORMAT_UINT8 ||
                fread(in.ptr, 1, n, stdin) != n)
                return 7;
        } else
            memset(in.ptr, 128, vip_get_buffer_size(in.buf));
        OK(vip_flush_buffer(in.buf, VIP_BUFFER_OPER_TYPE_FLUSH));
    }
    int async = atoi(v[3]);
    puts("input_ns,run_ns,output_ns,hw_us,cycles,mae,max,value0");
    {
        Report report;
        int count = atoi(v[4]);
        long end = ns() - 1000000000L * count;
        long release = ns();
        long step = argc == 6 ? 1000000000L / atoi(v[5]) : 0;
        for (int i = 0; count < 0 ? ns() < end : i < count; i++) {
            if (step) {
                timespec t{release / 1000000000L, release % 1000000000L};
                clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr);
                release += step;
            }
            long a = ns();
            if (!synthetic) {
                in.set(&samples.x[i % 64 * n]);
                OK(vip_flush_buffer(in.buf, VIP_BUFFER_OPER_TYPE_FLUSH));
            }
            long b = ns();
            if (async) {
                OK(vip_trigger_network(net));
                OK(vip_wait_network(net));
            } else
                OK(vip_run_network(net));
            long c = ns();
            for (auto &o : out)
                OK(vip_flush_buffer(o.buf, VIP_BUFFER_OPER_TYPE_INVALIDATE));
            double sum = 0, mx = 0;
            if (!synthetic)
                for (unsigned j = 0; j < m; j++) {
                    double e = fabs(out[0].get(j) - samples.ref[i % 64 * m + j]);
                    sum += e;
                    mx = std::max(mx, e);
                }
            if (test_nms) {
                static box picked[25200];
                float *heads[3];
                for (int j = 0; j < 3; j++) {
                    if (out[j].p.data_format != VIP_BUFFER_FORMAT_FP32 ||
                        out[j].n != unsigned(85 * 3 * (80 >> j) * (80 >> j)))
                        return 8;
                    heads[j] = static_cast<float *>(out[j].ptr);
                }
                int proposed;
                int actual = yolo_boxes(heads, picked, &proposed);
                if (!i) {
                    printf("# NMS proposed=%d kept=%d\n", proposed, actual);
                    for (int j = 0; j < actual; j++) {
                        auto &obj = picked[j];
                        printf("# public sample %d %.3f %.1f %.1f %.1f %.1f\n", obj.label, obj.score,
                               obj.x, obj.y, obj.w, obj.h);
                    }
                }
            }
            float first = out[0].get(0);
            long d = ns();
            vip_inference_profile_t profile{};
            OK(vip_query_network(net, VIP_NETWORK_PROP_PROFILING, &profile));
            printf("%ld,%ld,%ld,%u,%u,%g,%g,%g\n", b - a, c - b, d - c, profile.inference_time,
                   profile.total_cycle, sum / m, mx, first);
        }
    }
    OK(vip_finish_network(net));
    in.close();
    for (auto &o : out)
        o.close();
    OK(vip_destroy_network(net));
    OK(vip_destroy());
}
