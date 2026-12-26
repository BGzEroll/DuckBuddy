#pragma once
#include "imu.h"

namespace imu {
constexpr unsigned fifo_words = 3;
extern float tick_seconds;
void parse_fifo(const uint8_t *words);

} // namespace imu
