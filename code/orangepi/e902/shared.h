#pragma once
#include "../../protocol/codec.h"

namespace rt {
using u32 = uint32_t;
constexpr u32 once = 1, start = 2, stop = 3, ping = 4;
constexpr unsigned period = 260000; // 26 MHz
struct Command {
    u32 ticket, for_tick, size, submitted_lo, submitted_hi;
    alignas(4) uint8_t frame[pdb::max_request];
};
struct Telemetry {
    u32 tick, ticket, started, finished, busy, size, wire_size, submitted_lo, submitted_hi, scheduled;
};
struct Feedback {
    Telemetry info;
    alignas(4) uint8_t data[512];
};
// 整个共享区只做对齐的 32 位访问。所有权在发布序号处交接。
struct Mail {
    u32 ready, fault, pc, mode, request, done, size, op, seq, length, status;
    u32 tick, submitted, published, skipped, expired, timer_irq, rx_irq, tx_irq, bell_irq;
    u32 now, next, running, clock_hz, irq_errors, partial, last_tx;
    u32 tx[pdb::max_request / 4], rx[(pdb::max_frame + 3) / 4];
    u32 base_size;
    u32 base[32];
    Command cmd[2];
    Feedback result[2];
};
static_assert(sizeof(Mail) <= 8192);
inline u32 get(const volatile u32 &v) {
#ifdef __riscv
    u32 x = v;
    asm volatile("fence" ::: "memory");
    return x;
#else
    return __atomic_load_n(&v, __ATOMIC_ACQUIRE);
#endif
}
inline void put(volatile u32 &v, u32 x) {
#ifdef __riscv
    asm volatile("fence" ::: "memory");
    v = x;
#else
    __atomic_store_n(&v, x, __ATOMIC_RELEASE);
#endif
}
inline void copy_in(uint8_t *dest, const volatile u32 *src, unsigned size) {
    for (unsigned i = 0; i < size; i += 4) {
        u32 v = __atomic_load_n(src + i / 4, __ATOMIC_RELAXED);
        dest[i] = v;
        dest[i + 1] = v >> 8;
        dest[i + 2] = v >> 16;
        dest[i + 3] = v >> 24;
    }
}
inline void copy_out(volatile u32 *dst, const uint8_t *src, unsigned size) {
    for (unsigned i = 0; i < size; i += 4) {
        u32 v = src[i] | src[i + 1] << 8 | src[i + 2] << 16 | u32(src[i + 3]) << 24;
        __atomic_store_n(dst + i / 4, v, __ATOMIC_RELAXED);
    }
}
} // namespace rt

namespace rt {
constexpr unsigned idle = 0, active = 1, error = 2;
inline void barrier() {
#ifdef __riscv
    asm volatile("fence" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}
// 最新指令只对投递时指定的一拍生效，过期时继续只读。
inline unsigned prepare(volatile Mail &m, u32 tick, uint8_t *frame, Telemetry &meta) {
    u32 ticket = get(m.submitted);
    if (ticket) {
        auto &slot = m.cmd[ticket & 1];
        if (get(slot.for_tick) == tick) {
            unsigned size = get(slot.size);
            if (size <= pdb::max_request) {
                copy_in(frame, reinterpret_cast<const volatile u32 *>(slot.frame), size);
                meta.submitted_lo = get(slot.submitted_lo);
                meta.submitted_hi = get(slot.submitted_hi);
                barrier();
                if (get(m.submitted) == ticket && get(slot.ticket) == ticket) {
                    meta.ticket = ticket;
                    return size;
                }
            }
        }
    }
    meta.ticket = meta.submitted_lo = meta.submitted_hi = 0;
    u32 n = m.base_size;
    uint8_t p[128];
    copy_in(p, m.base, n);
    return pdb::encode(frame, pdb::Exchange, tick, p, n);
}
inline void publish(volatile Mail &m, const Telemetry &info, const uint8_t *data) {
    auto &slot = m.result[info.tick & 1];
    auto *dest = reinterpret_cast<volatile u32 *>(&slot.info);
    const auto *src = reinterpret_cast<const uint8_t *>(&info);
    copy_out(dest, src, sizeof info);
    copy_out(reinterpret_cast<volatile u32 *>(slot.data), data, info.size);
    put(m.published, info.tick);
}
} // namespace rt
