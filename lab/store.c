#define _GNU_SOURCE
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
static double sec(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}
int main(int argc, char **argv) {
    int fd = open("/var/tmp/duck-lab-io",
                  O_RDWR | O_DIRECT | O_NOFOLLOW | (argc == 1 ? O_CREAT | O_EXCL : 0), 0600);
    if (fd < 0) {
        perror("open");
        return 1;
    }
    const int mb = 1024 * 1024;
    char *buf = aligned_alloc(4096, mb);
    for (int i = 0; i < mb; i++)
        buf[i] = rand();
    for (int test = argc > 1; test < 3; test++) {
        int size = test == 2 ? 4096 : mb, n = test == 2 ? 2048 : 128;
        double start = sec(), max = 0;
        for (int i = 0; i < n; i++) {
            long pos = test == 2 ? (rand() % 32768) * 4096L : i * mb;
            double t = sec();
            int r = test ? pread(fd, buf, size, pos) : pwrite(fd, buf, size, pos);
            if (r != size) {
                perror("io");
                return 1;
            }
            double dt = sec() - t;
            if (dt > max)
                max = dt;
        }
        if (!test)
            fsync(fd);
        double d = sec() - start;
        printf("test=%d %.3f MiB/s %.1f IOPS max_ms=%.3f\n", test, n * size / d / mb, n / d, max * 1000);
        fflush(stdout);
        if (argc > 1 && test == 2)
            test = 0;
    }
}
