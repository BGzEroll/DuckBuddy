#pragma once
#include <stdint.h>

// 仅用于非零正的物理量换算系数。
float scale_count(int16_t raw, float coefficient);
