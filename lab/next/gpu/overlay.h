#pragma once
#include <stdint.h>
#include <stdio.h>
struct depth {
    uint64_t read_ns;
    uint32_t seq;
    uint8_t luma[64];
};
int overlay_open(const int *fds, int count);
void compose(int index, const unsigned char *src, long t, FILE *log);
int check_depth(FILE *log, const unsigned char *y, int stride);
void overlay_close(void);
void save_depth(void);
