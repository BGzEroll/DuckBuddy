// 128 维合成特征的穷举匹配和拒识。输入用二进制定点生成，点积可在 FP32 中精确表示。
#define _GNU_SOURCE
#define CL_TARGET_OPENCL_VERSION 300
#include "common.h"
#include <arm_neon.h>
#include <sched.h>
#include <CL/cl.h>

enum { D = 128, N = 1024 };
static float a[D * N], b[D * N], scores[N * N], gpu[N * N];
static int reference[N], result[N], labels[N];
static unsigned rng = 733;
static float sign_value(void) {
    rng = rng * 1664525u + 1013904223u;
    return (rng >> 31 ? 1 : -1) * .0625f;
}
static int index_of(int i, int k) { return (i / 4) * 4 * D + 4 * k + i % 4; }
static void generate(int n, int round) {
    // 每对维度分别为 ±1/16、±1/8，每个描述子平方范数 1.25。
    for (int i = 0; i < n; i++) {
        int j = (i * 73 + 17 + round) % n;
        labels[i] = i % 8 == 0 ? -1 : j;
        for (int k = 0; k < D; k++) {
            float v = sign_value() * (1 + k % 2);
            a[index_of(i, k)] = v;
            b[index_of(j, k)] = labels[i] < 0 ? sign_value() * (1 + k % 2) : k < 8 ? -v : v;
        }
    }
}
static void neon(int n) {
    for (int y = 0; y < n; y += 4)
        for (int x = 0; x < n; x += 8) {
            float32x4_t acc[4][2] = {};
            for (int k = 0; k < D; k++) {
                float32x4_t u = vld1q_f32(a + y * D + k * 4);
                for (int p = 0; p < 2; p++) {
                    float32x4_t v = vld1q_f32(b + (x + 4 * p) * D + k * 4);
                    acc[0][p] = vfmaq_laneq_f32(acc[0][p], v, u, 0);
                    acc[1][p] = vfmaq_laneq_f32(acc[1][p], v, u, 1);
                    acc[2][p] = vfmaq_laneq_f32(acc[2][p], v, u, 2);
                    acc[3][p] = vfmaq_laneq_f32(acc[3][p], v, u, 3);
                }
            }
            for (int r = 0; r < 4; r++)
                for (int p = 0; p < 2; p++)
                    vst1q_f32(scores + (y + r) * n + x + 4 * p, acc[r][p]);
        }
    for (int y = 0; y < n; y++) {
        int which = -1;
        float best = .75f;
        for (int i = 0; i < n; i++)
            if (scores[y * n + i] > best) {
                best = scores[y * n + i];
                which = i;
            }
        reference[y] = which;
    }
}
static float packed_a[D * N], packed_b[D * N];
static void transpose(int n, const float *x, float *out) {
    for (int i = 0; i < n; i += 4)
        for (int k = 0; k < D; k++)
            vst1q_f32(out + k * n + i, vld1q_f32(x + i * D + k * 4));
}
int main(void) {
    const int packed = getenv("MATCH_PACKED") != NULL;
    cl_platform_id plat;
    cl_device_id dev;
    int e;
    CHECK(clGetPlatformIDs(1, &plat, NULL));
    CHECK(clGetDeviceIDs(plat, CL_DEVICE_TYPE_GPU, 1, &dev, NULL));
    char id[128];
    CHECK(clGetDeviceInfo(dev, CL_DEVICE_NAME, sizeof id, id, NULL));
    printf("# %s\n", id);
    REQUIRE(strstr(id, "PowerVR"));
    cl_context ctx = clCreateContext(NULL, 1, &dev, NULL, NULL, &e);
    CHECK(e);
    cl_command_queue q = clCreateCommandQueueWithProperties(ctx, dev, NULL, &e);
    CHECK(e);
    FILE *f = fopen("next/gpu/match.cl", "r");
    REQUIRE(f);
    char source[4096] = {};
    REQUIRE(fread(source, 1, sizeof(source) - 1, f) > 0);
    fclose(f);
    const char *s = source;
    cl_program program = clCreateProgramWithSource(ctx, 1, &s, NULL, &e);
    CHECK(e);
    CHECK(clBuildProgram(program, 1, &dev, packed ? "-DPACKED" : "", NULL, NULL));
    cl_kernel dot = clCreateKernel(program, "similarity", &e);
    CHECK(e);
    cl_kernel pick = clCreateKernel(program, "nearest", &e);
    CHECK(e);
    size_t sizes[] = {sizeof a, sizeof b, sizeof gpu, sizeof result};
    cl_mem mem[4];
    for (int i = 0; i < 4; i++) {
        mem[i] = clCreateBuffer(ctx, CL_MEM_READ_WRITE, sizes[i], NULL, &e);
        CHECK(e);
        if (i < 3)
            CHECK(clSetKernelArg(dot, i, sizeof(cl_mem), &mem[i]));
        if (i >= 2)
            CHECK(clSetKernelArg(pick, i - 2, sizeof(cl_mem), &mem[i]));
    }
    puts("core,n,iteration,neon_ns,upload_ns,compute_ns,read_ns,bad_matrix,bad_indices,bad_labels");
    for (int n = 128; n <= N; n *= 2) {
        size_t grid[] = {n / 4, n / 4}, local[] = {8, 8}, rows = n;
        for (int it = -1; it < 10; it++) {
            generate(n, it + 1);
            long start = stamp();
            neon(n);
            long cpu = stamp();
            if (packed) {
                transpose(n, a, packed_a);
                transpose(n, b, packed_b);
            }
            CHECK(clEnqueueWriteBuffer(q, mem[0], CL_FALSE, 0, n * D * 4, packed ? packed_a : a, 0, NULL,
                                       NULL));
            CHECK(clEnqueueWriteBuffer(q, mem[1], CL_TRUE, 0, n * D * 4, packed ? packed_b : b, 0, NULL,
                                       NULL));
            long written = stamp();
            CHECK(clEnqueueNDRangeKernel(q, dot, 2, NULL, grid, local, 0, NULL, NULL));
            size_t team = 64, total = packed ? rows * team : rows;
            CHECK(
                clEnqueueNDRangeKernel(q, pick, 1, NULL, &total, packed ? &team : NULL, 0, NULL, NULL));
            CHECK(clFinish(q));
            long done = stamp();
            CHECK(clEnqueueReadBuffer(q, mem[3], CL_TRUE, 0, n * 4, result, 0, NULL, NULL));
            long readback = stamp();
            // 全矩阵仅作逐元素核验，应用只需取匹配索引。
            CHECK(clEnqueueReadBuffer(q, mem[2], CL_TRUE, 0, n * n * 4, gpu, 0, NULL, NULL));
            int bad = 0, wrong = 0, miss = 0;
            for (int i = 0; i < n * n; i++)
                bad += gpu[i] != scores[i];
            for (int i = 0; i < n; i++) {
                wrong += result[i] != reference[i];
                miss += result[i] != labels[i];
            }
            if (it >= 0)
                printf("%d,%d,%d,%ld,%ld,%ld,%ld,%d,%d,%d\n", sched_getcpu(), n, it, cpu - start,
                       written - cpu, done - written, readback - done, bad, wrong, miss);
            REQUIRE(!bad && !wrong && !miss);
        }
    }
    for (int i = 0; i < 4; i++)
        clReleaseMemObject(mem[i]);
    clReleaseKernel(dot);
    clReleaseKernel(pick);
    clReleaseProgram(program);
    clReleaseCommandQueue(q);
    clReleaseContext(ctx);
}
