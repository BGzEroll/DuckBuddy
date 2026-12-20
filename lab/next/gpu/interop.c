#define CL_TARGET_OPENCL_VERSION 300
#include "common.h"
#include <CL/cl.h>
#include <CL/cl_ext.h>
#include <CL/cl_egl.h>
#include <drm/drm.h>
#include <drm/drm_fourcc.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl31.h>
#include <GLES2/gl2ext.h>
#include <vulkan/vulkan.h>
#define PROC(t, n) t n = (t)eglGetProcAddress(#n)
enum { BYTES = 256 * 256 * 4 };

static void cl_probe(const char *mode, int fd) {
    cl_platform_id plat;
    cl_device_id dev;
    int e;
    CHECK(clGetPlatformIDs(1, &plat, NULL));
    CHECK(clGetDeviceIDs(plat, CL_DEVICE_TYPE_GPU, 1, &dev, NULL));
    cl_context ctx = clCreateContext(NULL, 1, &dev, NULL, NULL, &e);
    CHECK(e);
    cl_command_queue q = clCreateCommandQueueWithProperties(ctx, dev, NULL, &e);
    CHECK(e);
    clEnqueueAcquireExternalMemObjectsKHR_fn take = NULL;
    clEnqueueReleaseExternalMemObjectsKHR_fn drop = NULL;
    cl_mem mem;
    int copy = dup(fd);
    if (!strncmp(mode, "arm", 3)) {
        clImportMemoryARM_fn import =
            (clImportMemoryARM_fn)clGetExtensionFunctionAddressForPlatform(plat, "clImportMemoryARM");
        REQUIRE(import);
        cl_import_properties_arm attr[] = {CL_IMPORT_TYPE_ARM, CL_IMPORT_TYPE_DMA_BUF_ARM,
                                           CL_IMPORT_DMA_BUF_DATA_CONSISTENCY_WITH_HOST_ARM, CL_TRUE, 0};
        if (!strcmp(mode, "arm"))
            attr[2] = 0;
        mem = import(ctx, CL_MEM_READ_WRITE, attr, &copy, BYTES, &e);
    } else {
        take = (clEnqueueAcquireExternalMemObjectsKHR_fn)clGetExtensionFunctionAddressForPlatform(
            plat, "clEnqueueAcquireExternalMemObjectsKHR");
        drop = (clEnqueueReleaseExternalMemObjectsKHR_fn)clGetExtensionFunctionAddressForPlatform(
            plat, "clEnqueueReleaseExternalMemObjectsKHR");
        REQUIRE(take && drop);
        cl_mem_properties attr[] = {CL_EXTERNAL_MEMORY_HANDLE_DMA_BUF_KHR, copy, 0};
        mem = clCreateBufferWithProperties(ctx, attr, CL_MEM_READ_WRITE, BYTES, NULL, &e);
    }
    CHECK(e);
    puts("import=0");
    const char *src = "kernel void f(global uint *a){int i=get_global_id(0); a[i]=(a[i]^0x501201deu)+i;}"
                      "kernel void observe(global const uint *a, global uint *b, uint offset){"
                      "uint i=get_global_id(0);b[offset+i]=a[i];}";
    cl_program pr = clCreateProgramWithSource(ctx, 1, &src, NULL, &e);
    CHECK(e);
    CHECK(clBuildProgram(pr, 1, &dev, "", NULL, NULL));
    cl_kernel k = clCreateKernel(pr, "f", &e);
    CHECK(e);
    CHECK(clSetKernelArg(k, 0, sizeof mem, &mem));
    if (take)
        CHECK(take(q, 1, &mem, 0, NULL, NULL));
    size_t n = BYTES / 4;
    cl_event event;
    cl_kernel observe = NULL;
    cl_mem mirror = NULL;
    if (getenv("CL_MIRROR")) {
        observe = clCreateKernel(pr, "observe", &e);
        CHECK(e);
        mirror = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, BYTES * 2, NULL, &e);
        CHECK(e);
        CHECK(clSetKernelArg(observe, 0, sizeof mem, &mem));
        CHECK(clSetKernelArg(observe, 1, sizeof mirror, &mirror));
        CHECK(clSetKernelArg(observe, 2, sizeof(cl_uint), &(cl_uint){0}));
        CHECK(clEnqueueNDRangeKernel(q, observe, 1, NULL, &n, NULL, 0, NULL, NULL));
    }
    CHECK(clEnqueueNDRangeKernel(q, k, 1, NULL, &n, NULL, 0, NULL, &event));
    if (observe) {
        CHECK(clSetKernelArg(observe, 2, sizeof(cl_uint), &(cl_uint){n}));
        CHECK(clEnqueueNDRangeKernel(q, observe, 1, NULL, &n, NULL, 0, NULL, NULL));
        unsigned *x = malloc(2 * BYTES);
        CHECK(clEnqueueReadBuffer(q, mirror, CL_TRUE, 0, 2 * BYTES, x, 0, NULL, NULL));
        unsigned in = 0, out = 0, changed = 0;
        for (unsigned i = 0; i < n; ++i) {
            in += x[i] != (0xff000000u | i);
            out += x[i + n] != (((0xff000000u | i) ^ 0x501201deu) + i);
            changed += x[i + n] != ((x[i] ^ 0x501201deu) + i);
        }
        printf("gpu_read_bad=%u gpu_result_bad=%u transform_bad=%u\n", in, out, changed);
        free(x);
        clReleaseKernel(observe);
        clReleaseMemObject(mirror);
    }
    if (drop)
        CHECK(drop(q, 1, &mem, 0, NULL, NULL));
    CHECK(clFinish(q));
    int status;
    CHECK(clGetEventInfo(event, CL_EVENT_COMMAND_EXECUTION_STATUS, sizeof(status), &status, NULL));
    printf("kernel_status=%d\n", status);
    clReleaseEvent(event);
    clReleaseMemObject(mem);
    clReleaseProgram(pr);
    clReleaseKernel(k);
    clReleaseCommandQueue(q);
    clReleaseContext(ctx);
}
// 通过 EGLImage 的第三条 OpenCL 路径，单独核对每个输入像素。
static void egl_cl(EGLDisplay d, EGLImage image) {
    cl_platform_id platform;
    cl_device_id dev;
    int e;
    CHECK(clGetPlatformIDs(1, &platform, NULL));
    CHECK(clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, 1, &dev, NULL));
    cl_context ctx = clCreateContext(NULL, 1, &dev, NULL, NULL, &e);
    CHECK(e);
    cl_command_queue q = clCreateCommandQueueWithProperties(ctx, dev, NULL, &e);
    CHECK(e);
    clCreateFromEGLImageKHR_fn import =
        (clCreateFromEGLImageKHR_fn)clGetExtensionFunctionAddressForPlatform(platform,
                                                                             "clCreateFromEGLImageKHR");
    clEnqueueAcquireEGLObjectsKHR_fn acq =
        (clEnqueueAcquireEGLObjectsKHR_fn)clGetExtensionFunctionAddressForPlatform(
            platform, "clEnqueueAcquireEGLObjectsKHR");
    clEnqueueReleaseEGLObjectsKHR_fn rel =
        (clEnqueueReleaseEGLObjectsKHR_fn)clGetExtensionFunctionAddressForPlatform(
            platform, "clEnqueueReleaseEGLObjectsKHR");
    REQUIRE(import && acq && rel);
    cl_mem im = import(ctx, d, image, CL_MEM_READ_ONLY, NULL, &e);
    CHECK(e);
    cl_mem dst = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, BYTES, NULL, &e);
    CHECK(e);
    const char *src =
        "kernel void readpic(read_only image2d_t im,global uchar4 *out){int i=get_global_id(0); "
        "out[i]=convert_uchar4_sat_rte(read_imagef(im,(int2)(i%256,i/256))*255.0f);}";
    cl_program pr = clCreateProgramWithSource(ctx, 1, &src, NULL, &e);
    CHECK(e);
    CHECK(clBuildProgram(pr, 1, &dev, "", NULL, NULL));
    cl_kernel k = clCreateKernel(pr, "readpic", &e);
    CHECK(e);
    CHECK(clSetKernelArg(k, 0, sizeof im, &im));
    CHECK(clSetKernelArg(k, 1, sizeof dst, &dst));
    CHECK(acq(q, 1, &im, 0, NULL, NULL));
    size_t n = BYTES / 4;
    CHECK(clEnqueueNDRangeKernel(q, k, 1, NULL, &n, NULL, 0, NULL, NULL));
    CHECK(rel(q, 1, &im, 0, NULL, NULL));
    CHECK(clFinish(q));
    unsigned *result = malloc(BYTES);
    CHECK(clEnqueueReadBuffer(q, dst, CL_TRUE, 0, BYTES, result, 0, NULL, NULL));
    int bad = 0;
    for (size_t i = 0; i < n; i++)
        bad += result[i] != (0xff000000u | i);
    printf("egl_cl bad=%d\n", bad);
    REQUIRE(!bad);
    free(result);
    clReleaseMemObject(im);
    clReleaseMemObject(dst);
    clReleaseKernel(k);
    clReleaseProgram(pr);
    clReleaseCommandQueue(q);
    clReleaseContext(ctx);
}
static void egl_probe(const char *mode, int fd) {
    EGLDisplay d = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);
    REQUIRE(eglInitialize(d, NULL, NULL));
    EGLint attrs[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
                      EGL_NONE};
    EGLConfig cfg;
    EGLint n;
    REQUIRE(eglChooseConfig(d, attrs, &cfg, 1, &n) && n);
    EGLContext c = eglCreateContext(d, cfg, 0, (EGLint[]){EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE});
    REQUIRE(eglMakeCurrent(d, 0, 0, c));
    printf("egl=%s\ngl=%s\n", eglQueryString(d, EGL_EXTENSIONS), glGetString(GL_RENDERER));
    PROC(PFNEGLQUERYDMABUFFORMATSEXTPROC, eglQueryDmaBufFormatsEXT);
    PROC(PFNEGLQUERYDMABUFMODIFIERSEXTPROC, eglQueryDmaBufModifiersEXT);
    EGLint fmts[256];
    int num = 0;
    if (eglQueryDmaBufFormatsEXT && eglQueryDmaBufFormatsEXT(d, 256, fmts, &num)) {
        for (int i = 0; i < num; i++) {
            printf("format=%.4s", (char *)&fmts[i]);
            EGLuint64KHR mods[24];
            EGLBoolean only[24];
            int count = 0;
            if (eglQueryDmaBufModifiersEXT &&
                eglQueryDmaBufModifiersEXT(d, fmts[i], 24, mods, only, &count))
                for (int j = 0; j < count; j++)
                    printf(" %llx:%d", (long long)mods[j], only[j]);
            puts("");
        }
    }
    if (!strcmp(mode, "list")) {
        GLint m;
        glGetIntegerv(GL_NUM_EXTENSIONS, &m);
        for (int i = 0; i < m; i++)
            puts((char *)glGetStringi(GL_EXTENSIONS, i));
        return;
    }
    int rgb = !strcmp(mode, "rgb") || !strcmp(mode, "eglcl"), fmt = rgb ? DRM_FORMAT_ABGR8888
                                                                    : !strcmp(mode, "nv12")
                                                                        ? DRM_FORMAT_NV12
                                                                        : DRM_FORMAT_NV21;
    EGLAttrib a[] = {EGL_WIDTH,
                     256,
                     EGL_HEIGHT,
                     256,
                     EGL_LINUX_DRM_FOURCC_EXT,
                     fmt,
                     EGL_DMA_BUF_PLANE0_FD_EXT,
                     fd,
                     EGL_DMA_BUF_PLANE0_OFFSET_EXT,
                     0,
                     EGL_DMA_BUF_PLANE0_PITCH_EXT,
                     rgb ? 1024 : 256,
                     EGL_DMA_BUF_PLANE1_FD_EXT,
                     fd,
                     EGL_DMA_BUF_PLANE1_OFFSET_EXT,
                     65536,
                     EGL_DMA_BUF_PLANE1_PITCH_EXT,
                     256,
                     EGL_YUV_COLOR_SPACE_HINT_EXT,
                     EGL_ITU_REC601_EXT,
                     EGL_SAMPLE_RANGE_HINT_EXT,
                     EGL_YUV_NARROW_RANGE_EXT,
                     EGL_NONE};
    if (rgb)
        a[12] = EGL_NONE;
    EGLImage image = eglCreateImage(d, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, NULL, a);
    printf("image=%d error=%x\n", !!image, eglGetError());
    REQUIRE(image);
    if (!strcmp(mode, "eglcl")) {
        egl_cl(d, image);
        eglDestroyImage(d, image);
        return;
    }
    GLuint tex;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex);
    PROC(PFNGLEGLIMAGETARGETTEXTURE2DOESPROC, glEGLImageTargetTexture2DOES);
    glEGLImageTargetTexture2DOES(GL_TEXTURE_EXTERNAL_OES, image);
    CHECK(glGetError());
    glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    const char *src =
        "#version 310 es\n#extension GL_OES_EGL_image_external_essl3: "
        "require\nlayout(local_size_x=8,local_size_y=8) in;layout(binding=0) uniform highp "
        "samplerExternalOES img; layout(std430,binding=1) buffer D{uint x[];};void main(){uvec2 "
        "p=gl_GlobalInvocationID.xy;x[p.y*256u+p.x]=packUnorm4x8(texture(img,(vec2(p)+.5)/256.));}";
    GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
    glShaderSource(shader, 1, &src, NULL);
    glCompileShader(shader);
    char msg[2048] = {0};
    glGetShaderInfoLog(shader, sizeof msg, NULL, msg);
    puts(msg);
    GLuint program = glCreateProgram();
    glAttachShader(program, shader);
    glLinkProgram(program);
    glUseProgram(program);
    CHECK(glGetError());
    GLuint ssbo;
    glGenBuffers(1, &ssbo);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, ssbo);
    glBufferData(GL_SHADER_STORAGE_BUFFER, BYTES, NULL, GL_STREAM_READ);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, ssbo);
    glDispatchCompute(32, 32, 1);
    glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);
    glFinish();
    CHECK(glGetError());
    unsigned *v = glMapBufferRange(GL_SHADER_STORAGE_BUFFER, 0, BYTES, GL_MAP_READ_BIT);
    REQUIRE(v);
    unsigned bad = 0;
    for (unsigned i = 0; i < 65536; i++) {
        if (rgb)
            bad += v[i] != (0xff000000u | i);
        else {
            // BT.601 limited range, Y=96/160, U=90, V=180。两种字节序必须恢复相同颜色。
            int ref[2][3] = {{176, 66, 17}, {251, 140, 91}};
            for (int j = 0; j < 3; j++)
                bad += abs((int)((v[i] >> (8 * j)) & 255) - ref[(i % 256) >= 128][j]) > 4;
        }
    }
    printf("first=%08x last=%08x bad=%u\n", v[0], v[65535], bad);
    glUnmapBuffer(GL_SHADER_STORAGE_BUFFER);
    eglDestroyImage(d, image);
    REQUIRE(!bad);
}
int main(int argc, char **argv) {
    if (argc != 3)
        return 1;
    setbuf(stdout, NULL);
    const char *mode = argv[1];
    int fd = heap_fd(argv[2], BYTES);
    uint32_t *v = mmap(0, BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    REQUIRE(v != MAP_FAILED);
    cpu_access(fd, DMA_BUF_SYNC_START);
    for (unsigned i = 0; i < BYTES / 4; i++)
        v[i] = 0xff000000u | i;
    if (!strncmp(mode, "nv", 2)) {
        memset(v, 128, BYTES);
        for (unsigned i = 0; i < 65536; i++)
            ((unsigned char *)v)[i] = i % 256 < 128 ? 96 : 160;
        for (unsigned i = 65536; i < 98304; i++)
            ((unsigned char *)v)[i] = ((i & 1) ^ (!strcmp(mode, "nv21"))) ? 180 : 90;
    }
    cpu_access(fd, DMA_BUF_SYNC_END);
    if (!strncmp(mode, "arm", 3) || !strcmp(mode, "khr")) {
        cl_probe(mode, fd);
        cpu_access(fd, DMA_BUF_SYNC_START);
        unsigned bad = 0;
        for (unsigned i = 0; i < BYTES / 4; i++)
            bad += v[i] != (((0xff000000u | i) ^ 0x501201deu) + i);
        printf("first=%08x last=%08x bad=%u\n", v[0], v[65535], bad);
        cpu_access(fd, DMA_BUF_SYNC_END);
        REQUIRE(!bad);
    } else if (!strcmp(mode, "prime")) {
        int dev = open(getenv("DRM") ?: "/dev/dri/renderD128", O_RDWR);
        struct drm_prime_handle h = {.fd = fd};
        if (ioctl(dev, DRM_IOCTL_PRIME_FD_TO_HANDLE, &h)) {
            perror("PRIME import");
            return 1;
        }
        h.flags = DRM_CLOEXEC | DRM_RDWR;
        CHECK(ioctl(dev, DRM_IOCTL_PRIME_HANDLE_TO_FD, &h));
        unsigned *alias = mmap(0, BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, h.fd, 0);
        REQUIRE(alias != MAP_FAILED);
        cpu_access(h.fd, DMA_BUF_SYNC_START);
        alias[0] = 733;
        cpu_access(h.fd, DMA_BUF_SYNC_END);
        cpu_access(fd, DMA_BUF_SYNC_START);
        REQUIRE(v[0] == 733);
        cpu_access(fd, DMA_BUF_SYNC_END);
        puts("PRIME alias ok");
    } else
        egl_probe(mode, fd);
    return 0;
}
