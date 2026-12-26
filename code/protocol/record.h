#pragma once
#include <stdint.h>
namespace direct {
struct Record {
  uint32_t magic, size, crc, check;
  uint64_t commit;
};
static_assert(sizeof(Record) == 24);
} // namespace direct
