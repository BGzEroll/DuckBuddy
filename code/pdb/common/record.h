#pragma once
#include <stdint.h>
namespace direct {
struct app_info {
  uint32_t magic, size, crc, check;
  uint64_t commit;
};
static_assert(sizeof(app_info) == 24);
} // namespace direct
