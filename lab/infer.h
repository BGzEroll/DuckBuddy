#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <sys/resource.h>
#include <vector>
static long ns(clockid_t c = CLOCK_MONOTONIC) {
    timespec t;
    clock_gettime(c, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
}
struct Samples {
    int n;
    std::vector<float> x, ref;
    Samples(const char *base, int n, int out) : n(n), x(n * 64), ref(out * 64) {
        if (*base == '-')
            return;
        auto load = [&](const char *suffix, std::vector<float> &v) {
            char name[256];
            snprintf(name, sizeof(name), "%s.%s", base, suffix);
            auto f = fopen(name, "rb");
            if (!f || fread(v.data(), sizeof(float), v.size(), f) != v.size())
                exit(3);
            fclose(f);
        };
        load("in", x);
        load("ref", ref);
    }
};
struct Report {
    long t = ns(), cpu = ns(CLOCK_PROCESS_CPUTIME_ID);
    ~Report() {
        rusage s;
        getrusage(RUSAGE_SELF, &s);
        printf("# wall_ns=%ld cpu_ns=%ld rss_KiB=%ld\n", ns() - t, ns(CLOCK_PROCESS_CPUTIME_ID) - cpu,
               s.ru_maxrss);
    }
};
