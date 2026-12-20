#define CL_TARGET_OPENCL_VERSION 120
#include <CL/cl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#define OK(x)                                                                                           \
    do {                                                                                                \
        int rc = (x);                                                                                   \
        if (rc) {                                                                                       \
            fprintf(stderr, "%s %d\n", #x, rc);                                                         \
            exit(1);                                                                                    \
        }                                                                                               \
    } while (0)
#include <time.h>
static long stamp(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
int main(int argc, char **v) {
    cl_platform_id platform;
    cl_device_id dev;
    cl_int e;
    OK(clGetPlatformIDs(1, &platform, NULL));
    OK(clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, 1, &dev, NULL));
    char name[256], ver[256];
    OK(clGetDeviceInfo(dev, CL_DEVICE_NAME, sizeof name, name, NULL));
    OK(clGetDeviceInfo(dev, CL_DEVICE_VERSION, sizeof ver, ver, NULL));
    printf("# %s %s\n", name, ver);
    cl_context ctx = clCreateContext(NULL, 1, &dev, NULL, NULL, &e);
    OK(e);
    cl_command_queue q = clCreateCommandQueue(ctx, dev, CL_QUEUE_PROFILING_ENABLE, &e);
    OK(e);
    const char *src = "kernel void test(global float4 *a){int i=get_global_id(0);float4 y=a[i]; for(int "
                      "j=0;j<512;j++)y=fma(y,0.9999f,0.0002f); a[i]=y;}";
    cl_program prog = clCreateProgramWithSource(ctx, 1, &src, NULL, &e);
    OK(e);
    OK(clBuildProgram(prog, 1, &dev, "", NULL, NULL));
    cl_kernel k = clCreateKernel(prog, "test", &e);
    OK(e);
    size_t n = 131072, bytes = n * 16;
    float *a = calloc(n, 16);
    cl_mem buf = clCreateBuffer(ctx, CL_MEM_READ_WRITE, bytes, NULL, &e);
    OK(e);
    OK(clSetKernelArg(k, 0, sizeof buf, &buf));
    puts("write_ns,kernel_ns,read_ns,GFLOPs,error");
    float ref = 0;
    for (int j = 0; j < 512; j++)
        ref = fmaf(ref, .9999f, .0002f);
    int count = atoi(v[1]);
    long end = stamp() - 1000000000L * count;
    for (int i = 0; count < 0 ? stamp() < end : i < count; i++) {
        cl_event ev[3];
        OK(clEnqueueWriteBuffer(q, buf, CL_FALSE, 0, bytes, a, 0, NULL, &ev[0]));
        OK(clEnqueueNDRangeKernel(q, k, 1, NULL, &n, NULL, 0, NULL, &ev[1]));
        OK(clEnqueueReadBuffer(q, buf, CL_TRUE, 0, bytes, a, 0, NULL, &ev[2]));
        cl_ulong d[3];
        for (int j = 0; j < 3; j++) {
            cl_ulong t, u;
            OK(clGetEventProfilingInfo(ev[j], CL_PROFILING_COMMAND_START, sizeof t, &t, NULL));
            OK(clGetEventProfilingInfo(ev[j], CL_PROFILING_COMMAND_END, sizeof u, &u, NULL));
            d[j] = u - t;
            clReleaseEvent(ev[j]);
        }
        float err = 0;
        for (int j = 0; j < 4 * n; j++) {
            err = fmaxf(err, fabsf(a[j] - ref));
            a[j] = 0;
        }
        printf("%lu,%lu,%lu,%.3f,%g\n", d[0], d[1], d[2], 8.0 * n * 512 / d[1], err);
        if (err > .0001)
            return 2;
    }
    clReleaseMemObject(buf);
    clReleaseKernel(k);
    clReleaseProgram(prog);
    clReleaseCommandQueue(q);
    clReleaseContext(ctx);
    free(a);
}
