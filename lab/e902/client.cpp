#include "mail.h"
#include <cstdio>
#include <ctime>
#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>
static long ns() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
struct Sample {
    unsigned bytes;
    long elapsed;
};
int main() {
    int fd = open("/dev/pdb-e902", O_RDWR);
    if (fd < 0) {
        perror("open");
        return 1;
    }
    volatile Box *m = (volatile Box *)mmap(nullptr, 8192, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (m == MAP_FAILED || m->ready != 0xe902)
        return 2;
    std::vector<Sample> samples;
    samples.reserve(5000);
    long t = ns();
    u32 seq = 0;
    for (unsigned n : {0, 16, 64, 256, 768}) {
        for (int k = 0; k < 1000; k++) {
            ++seq;
            long start = ns();
            m->words = n;
            for (unsigned i = 0; i < n; i++)
                m->a[i] = seq * 17 + i;
            m->seq = seq;
            __sync_synchronize();
            pollfd f{fd, POLLIN, 0};
            u32 events;
            if (write(fd, &seq, 4) != 4 || poll(&f, 1, 50) != 1 || read(fd, &events, 4) != 4)
                return 3;
            __sync_synchronize();
            if (m->fault || m->done != seq)
                return 4;
            for (unsigned i = 0; i < n; i++)
                if (m->b[i] != ((seq * 17 + i) ^ seq))
                    return 5;
            samples.push_back({n * 4, ns() - start});
        }
    }
    long end = ns();
    printf("# host_ns=%ld ticks=%u cycles=%u periods=%u missed=%u maxlate=%u sumlate=%u bells=%u "
           "fault=%u\n",
           end - t, m->tick - m->start_tick, m->cycle - m->start_cycle, m->periods, m->missed,
           m->maxlate, m->total_late, m->bells, m->fault);
    printf("# ticks_hist");
    for (unsigned i = 0; i < 64; i++)
        printf(" %u", m->hist[i]);
    puts("");
    munmap((void *)m, 8192);
    close(fd);
    puts("bytes,rtt_ns");
    for (auto s : samples)
        printf("%u,%ld\n", s.bytes, s.elapsed);
}
