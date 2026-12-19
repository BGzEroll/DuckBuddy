#pragma once
#include "../host/codec.h"
namespace rt {
// ARM 物理 0x66000，E902 0x40026000。设备内存只作对齐的 32 位访问。
struct Mail {
    uint32_t ready, fault, pc, timer, cycles, uart, dma, clic;
    uint32_t request, done, op, seq, size, mode, length, status;
    uint32_t began, finished, skipped, receive_count, next, irq_count, notified, reserved;
    uint32_t tx[pdb::max_request / 4], rx[(pdb::max_frame + 3) / 4];
};
static_assert(sizeof(Mail) <= 8192);
constexpr unsigned ping = 1, periodic = 2, stop = 3;
} // namespace rt
