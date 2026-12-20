#define _GNU_SOURCE
#include <errno.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

static long ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
struct sample {
    long wake, finish;
    int cpu;
};
int main(int argc, char **v) {
    if (argc != 6)
        return 2;
    int hz = atoi(v[1]), count = hz * atoi(v[2]), policy = atoi(v[3]), lock = atoi(v[4]),
        work = atoi(v[5]);
    long step = 1000000000L / hz;
    struct sample *s = calloc(count, sizeof(*s));
    struct sched_param pri = {.sched_priority = policy ? 60 : 0};
    if ((lock && mlockall(MCL_CURRENT | MCL_FUTURE)) || sched_setscheduler(0, policy, &pri)) {
        perror("setup");
        return 1;
    }
    struct rusage a, b;
    getrusage(RUSAGE_SELF, &a);
    long due = ns() + 10000000;
    volatile double y = 0.1;
    for (int i = 0; i < count; i++, due += step) {
        struct timespec deadline = {due / 1000000000L, due % 1000000000L};
        int e;
        do
            e = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL);
        while (e == EINTR);
        if (e)
            return e;
        long start = ns();
        double x = y;
        for (int j = 0; j < work; j++)
            x = 0.99999 * x + 0.00001;
        y = x;
        s[i] = (struct sample){start - due, ns() - due, sched_getcpu()};
    }
    getrusage(RUSAGE_SELF, &b);
    sched_setscheduler(0, SCHED_OTHER, &(struct sched_param){0});
    printf("# hz=%d policy=%d lock=%d work=%d minor=%ld major=%ld voluntary=%ld involuntary=%ld\n", hz,
           policy, lock, work, b.ru_minflt - a.ru_minflt, b.ru_majflt - a.ru_majflt,
           b.ru_nvcsw - a.ru_nvcsw, b.ru_nivcsw - a.ru_nivcsw);
    printf("# first_due_ns=%ld\n", due - count * step);
    puts("wake_ns,finish_ns,cpu");
    for (int i = 0; i < count; i++)
        printf("%ld,%ld,%d\n", s[i].wake, s[i].finish, s[i].cpu);
}
