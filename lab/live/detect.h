#pragma once
#include <stdio.h>
struct timing {
    long scale_us, rgb_us, vip_us, done_us;
    unsigned hw_us, cycles;
    double score_mean;
    int proposed, kept;
    long post_us;
};
int detect_open(int w, int h, FILE *report, int gpu, int overlap);
int detect_start(int fd, struct timing *t);
int detect_join(void);
void detect_close(void);
