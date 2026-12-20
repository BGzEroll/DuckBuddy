#define _GNU_SOURCE
#define CL_TARGET_OPENCL_VERSION 300
#include "vkc.h"
#include <arm_neon.h>
#include <math.h>
#include <sched.h>
#include <CL/cl.h>
#include <CL/cl_ext.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl31.h>

static const char *name;
static int backend;
static Compute vk;
static Storage a, b;
static EGLDisplay d;
static EGLContext ec;
static GLuint buf[2], prog;
static cl_context ctx;
static cl_device_id dev;
static cl_command_queue q;
static cl_mem ci, co;
static cl_program cp;
static cl_kernel ck;
static unsigned *src, *dst;
static int width, wg, vec;
static size_t bytes;
static int same(const char *s) { return !strcmp(name, s); }
static long cpu(void) {
    struct timespec t;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
static void init(const char *api) {
    if (!strcmp(api, "vk")) {
        backend = 1;
        vk_start(&vk);
    } else if (!strcmp(api, "es")) {
        backend = 2;
        d = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, NULL, NULL);
        REQUIRE(eglInitialize(d, NULL, NULL));
        EGLConfig cfg;
        EGLint n;
        REQUIRE(eglChooseConfig(d,
                                (EGLint[]){EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE,
                                           EGL_OPENGL_ES3_BIT, EGL_NONE},
                                &cfg, 1, &n) &&
                n);
        ec = eglCreateContext(d, cfg, 0, (EGLint[]){EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE});
        REQUIRE(eglMakeCurrent(d, 0, 0, ec));
        printf("# %s\n", glGetString(GL_RENDERER));
        REQUIRE(strstr((const char *)glGetString(GL_RENDERER), "PowerVR"));
    } else if (!strcmp(api, "cl")) {
        backend = 3;
        cl_platform_id p;
        int e;
        CHECK(clGetPlatformIDs(1, &p, NULL));
        CHECK(clGetDeviceIDs(p, CL_DEVICE_TYPE_GPU, 1, &dev, NULL));
        char id[128];
        CHECK(clGetDeviceInfo(dev, CL_DEVICE_NAME, sizeof id, id, NULL));
        printf("# %s\n", id);
        cl_device_fp_config fp;
        CHECK(clGetDeviceInfo(dev, CL_DEVICE_HALF_FP_CONFIG, sizeof fp, &fp, NULL));
        printf("# half_config=%llx rte=%d rtz=%d fma=%d reference=%s\n", (unsigned long long)fp,
               !!(fp & CL_FP_ROUND_TO_NEAREST), !!(fp & CL_FP_ROUND_TO_ZERO), !!(fp & CL_FP_FMA),
               getenv("CHECK_RTZ") ? "rtz" : "rte");
        ctx = clCreateContext(NULL, 1, &dev, NULL, NULL, &e);
        CHECK(e);
        q = clCreateCommandQueueWithProperties(ctx, dev, NULL, &e);
        CHECK(e);
    } else
        REQUIRE(!strcmp(api, "cpu"));
}
static void alloc_buffers(void) {
    bytes = 4 * width * width;
    src = aligned_alloc(64, bytes);
    dst = aligned_alloc(64, bytes);
    if (backend == 1) {
        vk_storage(&vk, &a, bytes, -1);
        vk_storage(&vk, &b, bytes, -1);
    }
    if (backend == 2) {
        glGenBuffers(2, buf);
        for (int i = 0; i < 2; i++) {
            glBindBuffer(GL_SHADER_STORAGE_BUFFER, buf[i]);
            glBufferData(GL_SHADER_STORAGE_BUFFER, bytes, NULL, GL_DYNAMIC_COPY);
            glBindBufferBase(GL_SHADER_STORAGE_BUFFER, i, buf[i]);
        }
        CHECK(glGetError());
    }
    if (backend == 3) {
        int e;
        ci = clCreateBuffer(ctx, CL_MEM_READ_ONLY, bytes, NULL, &e);
        CHECK(e);
        co = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, bytes, NULL, &e);
        CHECK(e);
    }
}
static void free_buffers(void) {
    free(src);
    free(dst);
    if (backend == 1) {
        vk_drop(&vk, &a);
        vk_drop(&vk, &b);
        a = (Storage){0};
        b = (Storage){0};
    }
    if (backend == 2)
        glDeleteBuffers(2, buf);
    if (backend == 3) {
        clReleaseMemObject(ci);
        clReleaseMemObject(co);
    }
}
static void program(const char *api) {
    char path[128];
    snprintf(path, sizeof path, "next/kernels/%s-%d.%s%s", name, wg, api, backend == 1 ? ".spv" : "");
    if (backend == 1) {
        vk_shader(&vk, path);
        return;
    }
    if (!backend)
        return;
    FILE *f = fopen(path, "r");
    REQUIRE(f);
    char code[8192] = {0};
    REQUIRE(fread(code, 1, sizeof code - 1, f) > 0);
    fclose(f);
    const char *s = code;
    if (backend == 2) {
        GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
        glShaderSource(shader, 1, &s, NULL);
        glCompileShader(shader);
        GLint ok;
        glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[2048];
            glGetShaderInfoLog(shader, sizeof log, NULL, log);
            fprintf(stderr, "%s %s\n", path, log);
            exit(1);
        }
        if (prog)
            glDeleteProgram(prog);
        prog = glCreateProgram();
        glAttachShader(prog, shader);
        glLinkProgram(prog);
        glDeleteShader(shader);
        glUseProgram(prog);
        CHECK(glGetError());
    } else {
        int e;
        if (ck) {
            clReleaseKernel(ck);
            clReleaseProgram(cp);
        }
        cp = clCreateProgramWithSource(ctx, 1, &s, NULL, &e);
        CHECK(e);
        if (clBuildProgram(cp, 1, &dev, getenv("CLFLAGS") ?: "", NULL, NULL)) {
            char log[4096];
            clGetProgramBuildInfo(cp, dev, CL_PROGRAM_BUILD_LOG, sizeof log, log, NULL);
            fprintf(stderr, "%s %s\n", path, log);
            exit(1);
        }
        ck = clCreateKernel(cp, "compute", &e);
        CHECK(e);
        CHECK(clSetKernelArg(ck, 0, sizeof ci, &ci));
        CHECK(clSetKernelArg(ck, 1, sizeof co, &co));
    }
}
static void write_data(void) {
    if (backend == 1)
        memcpy(a.map, src, bytes);
    if (backend == 2) {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, buf[0]);
        glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, bytes, src);
        glFinish();
    }
    if (backend == 3)
        CHECK(clEnqueueWriteBuffer(q, ci, CL_TRUE, 0, bytes, src, 0, NULL, NULL));
}
static void read_data(void) {
    if (backend == 1)
        memcpy(dst, b.map, bytes);
    if (backend == 2) {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, buf[1]);
        const void *ptr = glMapBufferRange(GL_SHADER_STORAGE_BUFFER, 0, bytes, GL_MAP_READ_BIT);
        REQUIRE(ptr);
        memcpy(dst, ptr, bytes);
        glUnmapBuffer(GL_SHADER_STORAGE_BUFFER);
    }
    if (backend == 3)
        CHECK(clEnqueueReadBuffer(q, co, CL_TRUE, 0, bytes, dst, 0, NULL, NULL));
}
static unsigned sobel(int i) {
    int w = width;
    if (i < w || i >= w * (w - 1) || i % w == 0 || i % w == w - 1)
        return 0;
    const unsigned *t = src + i;
    int dx = (int)(t[-w + 1] + 2 * t[1] + t[w + 1]) - (int)(t[-w - 1] + 2 * t[-1] + t[w - 1]);
    int dy = (int)(t[w - 1] + 2 * t[w] + t[w + 1]) - (int)(t[-w - 1] + 2 * t[-w] + t[-w + 1]);
    return abs(dx) + abs(dy);
}
static unsigned denoise(int i) {
    int x = i % width, y = i / width;
    if (x < 4 || x >= width - 4 || y < 4 || y >= width - 4)
        return src[i];
    int sum = 0, n = 0;
    for (int k = -4; k <= 4; k++)
        for (int j = -4; j <= 4; j++) {
            int z = src[i + k * width + j];
            if (abs(z - (int)src[i]) < 40) {
                sum += z;
                n++;
            }
        }
    return sum / n;
}
static void cpu_filter(void) {
    int w = width;
    for (int y = 0; y < w; y++) {
        int x = 0;
        for (; x < 4; x++)
            dst[y * w + x] = denoise(y * w + x);
        if (y >= 4 && y < w - 4)
            for (; x < w - 4; x += 4) {
                unsigned *p = src + y * w + x;
                uint32x4_t center = vld1q_u32(p), sum = vdupq_n_u32(0), n = sum;
                for (int k = -4; k <= 4; k++)
                    for (int j = -4; j <= 4; j++) {
                        uint32x4_t z = vld1q_u32(p + k * w + j);
                        uint32x4_t valid = vcltq_u32(vabdq_u32(z, center), vdupq_n_u32(40));
                        sum = vaddq_u32(sum, vandq_u32(z, valid));
                        n = vsubq_u32(n, valid);
                    }
                vst1q_u32(dst + y * w + x,
                          vcvtq_u32_f32(vdivq_f32(vcvtq_f32_u32(sum), vcvtq_f32_u32(n))));
            }
        for (; x < w; x++)
            dst[y * w + x] = denoise(y * w + x);
    }
}
static void cpu_sobel(void) {
    int w = width;
    memset(dst, 0, bytes);
    for (int y = 1; y < w - 1; y++) {
        int x = 1;
        for (; x + 4 < w; x += 4) {
            int32_t *p = (int32_t *)src + y * w + x;
            int32x4_t tl = vld1q_s32(p - w - 1), tr = vld1q_s32(p - w + 1), bl = vld1q_s32(p + w - 1),
                      br = vld1q_s32(p + w + 1);
            int32x4_t dx = tr + br - tl - bl + 2 * (vld1q_s32(p + 1) - vld1q_s32(p - 1));
            int32x4_t dy = bl + br - tr - tl + 2 * (vld1q_s32(p + w) - vld1q_s32(p - w));
            vst1q_s32((int32_t *)dst + y * w + x, vabsq_s32(dx) + vabsq_s32(dy));
        }
        for (; x < w - 1; x++)
            dst[y * w + x] = sobel(y * w + x);
    }
}
static void neon(void) {
    int n = width * width;
    if (same("copy"))
        memcpy(dst, src, bytes);
    else if (same("denoise"))
        cpu_filter();
    else if (same("sobel"))
        cpu_sobel();
    else if (same("mul")) {
        for (int i = 0; i < n; i += 4) {
            uint32x4_t z = vld1q_u32(src + i);
            for (int j = 0; j < 128; j++)
                z = vmlaq_n_u32(vdupq_n_u32(1013904223), z, 1664525);
            vst1q_u32(dst + i, z);
        }
    } else if (same("f16")) {
        for (int i = 0; i < n * 2; i += 32) {
            float16x8_t z[4];
            for (int j = 0; j < 4; j++)
                z[j] = vld1q_f16((float16_t *)src + i + j * 8);
            for (int k = 0; k < 256; k++)
                for (int j = 0; j < 4; j++)
                    z[j] = vfmaq_n_f16(vdupq_n_f16(.00390625), z[j], .998046875);
            for (int j = 0; j < 4; j++)
                vst1q_f16((float16_t *)dst + i + j * 8, z[j]);
        }
    } else {
        for (int i = 0; i < n; i += 16) {
            float32x4_t z[4];
            for (int j = 0; j < 4; j++)
                z[j] = vld1q_f32((float *)src + i + j * 4);
            for (int k = 0; k < 256; k++)
                for (int j = 0; j < 4; j++)
                    z[j] = vfmaq_n_f32(vdupq_n_f32(.00390625), z[j], .998046875);
            for (int j = 0; j < 4; j++)
                vst1q_f32((float *)dst + i + j * 4, z[j]);
        }
    }
}
static void process(int batch) {
    if (backend == 0) {
        for (int j = 0; j < batch; j++)
            neon();
    }
    if (backend == 1)
        vk_run(&vk);
    if (backend == 2) {
        for (int j = 0; j < batch; j++) {
            glDispatchCompute(width / vec / 16, width / (wg / 16), 1);
            glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT);
        }
        glFinish();
        CHECK(glGetError());
    }
    if (backend == 3) {
        size_t global[] = {width / vec, width}, local[] = {16, wg / 16};
        for (int j = 0; j < batch; j++)
            CHECK(clEnqueueNDRangeKernel(q, ck, 2, NULL, global, local, 0, NULL, NULL));
        CHECK(clFinish(q));
    }
}
static void fill(void) {
    for (unsigned i = 0; i < bytes / 4; i++) {
        unsigned z = i * 747796405u + 2891336453u;
        z ^= z >> 16;
        if (same("f16")) {
            ((__fp16 *)src)[2 * i] = (z & 255) / 256.f;
            ((__fp16 *)src)[2 * i + 1] = ((z >> 8) & 255) / 256.f;
        } else if (name[0] == 'f')
            ((float *)src)[i] = (z & 255) / 256.f;
        else
            src[i] = z & 255;
    }
}
static double verify(void) {
    double worst = 0;
    if (name[0] == 'f') {
        float ref[256];
        int half = same("f16");
        for (int i = 0; i < 256; i++) {
            float z = i / 256.f;
            for (int j = 0; j < 256; j++) {
                z = fmaf(z, .998046875f, .00390625f);
                if (half) {
                    // 本组输入和每个中间结果均为正数。对向上取整的值退回一个 binary16 表示。
                    union {
                        __fp16 value;
                        uint16_t bits;
                    } h = {.value = (__fp16)z};
                    if (backend == 3 && getenv("CHECK_RTZ") && h.value > z)
                        h.bits--;
                    z = h.value;
                }
            }
            ref[i] = z;
        }
        for (int i = 0; i < width * width * (1 + half); i++) {
            float x = half ? ((__fp16 *)src)[i] : ((float *)src)[i],
                  y = half ? ((__fp16 *)dst)[i] : ((float *)dst)[i];
            if (i < 3 && half && width == 64)
                fprintf(stderr, "f16 input=%g ref=%g got=%g\n", x, ref[(int)(x * 256)], y);
            if (!isfinite(y))
                return INFINITY;
            worst = fmax(worst, fabsf(y - ref[(int)(x * 256)]));
        }
    } else {
        unsigned lut[256];
        for (int j = 0; j < 256; j++) {
            lut[j] = j;
            for (int k = 0; k < 128; k++)
                lut[j] = lut[j] * 1664525u + 1013904223u;
        }
        int mode = same("copy") ? 0 : same("mul") ? 1 : same("denoise") ? 2 : 3;
        for (int i = 0; i < width * width; i++) {
            unsigned val = mode == 0   ? src[i]
                           : mode == 1 ? lut[src[i]]
                           : mode == 2 ? denoise(i)
                                       : sobel(i);
            worst += val != dst[i];
        }
    }
    return worst;
}
int main(int argc, char **v) {
    REQUIRE(argc >= 2);
    setbuf(stdout, NULL);
    init(v[1]);
    int failed = 0;
    int sizes[] = {64, 256, 512};
    const char *ops[] = {"copy", "f1",    "f4",   "f4",     "f4",     "f16",
                         "mul",  "sobel", "tile", "column", "denoise"};
    int groups[] = {128, 128, 32, 128, 256, 128, 128, 128, 256, 128, 128};
    puts("api,core,op,width,wg,batch,iteration,upload_ns,submit_wait_ns,read_ns,maxerr");
    for (int s = 0; s < 3; s++) {
        width = sizes[s];
        alloc_buffers();
        for (size_t k = 0; k < sizeof(groups) / sizeof(groups[0]); k++) {
            name = ops[k];
            wg = groups[k];
            vec = same("f4") ? 4 : 1;
            if (argc > 2 && !same(v[2]))
                continue;
            if (!backend && (same("tile") || same("column") || same("f1") || wg != 128))
                continue;
            if (backend == 2 && same("f16"))
                continue;
            fill();
            program(v[1]);
            for (int batch = 1; batch <= 4; batch *= 4) {
                if (backend == 1)
                    vk_record(&vk, &a, &b, width / vec / 16, width / (wg / 16), batch);
                int loops = width == 512 ? 5 : 8;
                for (int j = -1; j < loops; j++) {
                    long start = stamp();
                    write_data();
                    long mid = stamp();
                    process(batch);
                    long end = stamp();
                    read_data();
                    long done = stamp();
                    if (j < 0)
                        continue;
                    double err = j ? 0 : verify();
                    printf("%s,%d,%s,%d,%d,%d,%d,%ld,%ld,%ld,%g\n", v[1], sched_getcpu(), name, width,
                           wg, batch, j, mid - start, end - mid, done - end, err);
                    if (err > (same("f16") ? .001 : 1e-5))
                        failed = 3;
                }
            }
        }
        free_buffers();
    }
    if (backend == 1)
        vk_end(&vk);
    return failed;
}
