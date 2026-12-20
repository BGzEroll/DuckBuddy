#pragma once
#include <stdio.h>
int encode_open(int width, int height, int fps, const int *fds, int count, FILE *log, int hevc,
                int overlay);
int encode_frame(unsigned index, long pts);
int encode_close(FILE *log);
