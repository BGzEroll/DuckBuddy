#define _GNU_SOURCE
#include <arm_neon.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
static long ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC_RAW, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
int main(int argc, char **argv) {
    const int n = 16777216;
    int *a = malloc(n * 4), *b = malloc(n * 4);
    memset(a, 1, n * 4);
    memset(b, 2, n * 4);
    for (int size = 8192; size <= n; size *= 16) {
        for (int i = 0; i < size; i++)
            a[i] = i;
        for (int i = size - 1; i > 0; i--) {
            int j = rand() % i, t = a[j];
            a[j] = a[i];
            a[i] = t;
        }
        int x = 0;
        long t = ns();
        for (int i = 0; i < 1000000; i++)
            x = a[x];
        printf("latency %d %d %.3f ns %d\n", sched_getcpu(), size * 4, (ns() - t) * 1e-6, x);
    }
    long t = ns();
    for (int i = 0; i < 10; i++) {
        memcpy(b, a, n * 4);
        asm volatile("" ::"r"(b) : "memory");
    }
    printf("copy %d %.3f GB/s\n", sched_getcpu(), n * 40.0 / (ns() - t));
    float32x4_t x[8], m = vdupq_n_f32(.999999f);
    for (int j = 0; j < 8; j++)
        x[j] = vdupq_n_f32(j);
    do {
        t = ns();
        for (int i = 0; i < 4000000; i++)
            for (int j = 0; j < 8; j++)
                x[j] = vfmaq_f32(m, x[j], m);
        float sum = 0;
        for (int j = 0; j < 8; j++)
            sum += vaddvq_f32(x[j]);
        printf("neon %d %.3f GFLOP/s %.1f\n", sched_getcpu(), 256e6 / (ns() - t), sum);
        fflush(stdout);
    } while (argc > 1);
}
