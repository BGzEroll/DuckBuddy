#include "shared.h"
using u32 = uint32_t;
using u8 = uint8_t;
namespace {
auto &box = *reinterpret_cast<volatile rt::Mail *>(0x40026000);
inline volatile u32 &reg(u32 a) { return *reinterpret_cast<volatile u32 *>(a); }
inline volatile u32 &uart(u32 off) { return reg(0x7080000 + off); }
inline volatile u8 &irq(u32 line, u32 off) {
    return *reinterpret_cast<volatile u8 *>(0xe0801000 + line * 4 + off);
}
inline u32 tick() { return reg(0xe000bff8); }
inline u32 cycles() {
    u32 t;
    asm volatile("csrr %0,mcycle" : "=r"(t));
    return t;
}
inline void barrier() { asm volatile("fence" ::: "memory"); }
constexpr u32 interval = 260000; // MTIME 26 MHz
void alarm(u32 at) {
    reg(0xe0004004) = ~0u;
    reg(0xe0004000) = at;
    u32 now = tick();
    reg(0xe0004004) = reg(0xe000bffc) + (at < now && now - at > 0x80000000u);
}
extern "C" __attribute__((interrupt("machine"), aligned(64))) void handler() {
    u32 c;
    asm volatile("csrr %0,mcause" : "=r"(c));
    if ((c & 0xff) != 7) {
        box.fault = c;
        asm volatile("csrr %0,mepc" : "=r"(c));
        box.pc = c;
        for (;;) asm volatile("wfi");
    }
    reg(0xe0004004) = ~0u;
    ++box.irq_count;
}
alignas(4) u8 wire[4096], data[1420];
u32 next;
void finish(unsigned length, unsigned error) {
    for (unsigned i = 0; i < (length + 3) / 4; i++) {
        auto p = data + 4 * i;
        box.rx[i] = p[0] | p[1] << 8 | p[2] << 16 | u32(p[3]) << 24;
    }
    box.length = length;
    box.status = error;
    box.finished = tick();
    barrier();
    box.done = box.request;
}
void send(unsigned &sent, unsigned n) {
    unsigned space = 64 - uart(0x80);
    while (sent < n && space--) {
        uart(0) = (box.tx[sent >> 2] >> ((sent & 3) * 8)) & 255;
        ++sent;
    }
}
void wait_at(u32 at) {
    asm volatile("csrci mstatus,8" ::: "memory");
    alarm(at);
    asm volatile("wfi; csrsi mstatus,8" ::: "memory");
}
void exchange() {
    unsigned n = box.size;
    if (n == 0 || n > pdb::max_request) {
        finish(0, 1);
        return;
    }
    if (box.mode == rt::periodic) {
        u32 now = tick();
        if (!next)
            next = now;
        else if (int(now - next) > 0) {
            ++box.skipped;
            next = now;
        }
        if (int(next - now) > 100) wait_at(next);
        next += interval;
    } else
        next = 0;
    box.next = next;
    unsigned sent = 0, got = 0;
    u32 start = tick();
    box.began = start;
    send(sent, n);
    for (;;) {
        // 64 B FIFO，最迟每 100 µs 服务一次。只按硬件 FIFO 状态搬运。
        wait_at(tick() + 2600);
        if (sent < n) send(sent, n);
        unsigned available = uart(0x84);
        if (got + available > sizeof wire) {
            finish(0, 2);
            return;
        }
        for (unsigned i = 0; i < available; i++) wire[got++] = uart(0);
        if (available && got >= 26) {
            box.receive_count = got;
            for (unsigned i = got > pdb::max_frame ? got - pdb::max_frame : 0; i <= got - 26; i++) {
                if (wire[i] != 0xd5 || wire[i + 1] != 0x52 ||
                    i + wire[i + 2] + 128u * wire[i + 3] != got)
                    continue;
                unsigned size = pdb::decode(data, wire + i, got - i, pdb::Command(box.op), box.seq);
                if (size) {
                    finish(size, 0);
                    return;
                }
            }
        }
        if (tick() - start > 1300000) {
            finish(0, 3);
            return;
        }
    }
}
} // namespace
extern "C" void run() {
    box.uart = uart(0x7c);
    box.dma = reg(0x04601028);
    box.clic = reg(0xe0800004);
    asm volatile("csrw mtvec,%0" ::"r"(handler));
    irq(7, 2) = 0;
    irq(7, 3) = 255;
    irq(7, 1) = 1;
    box.ready = 0xe902;
    for (;;) {
        box.timer = tick();
        box.cycles = cycles();
        if (box.request == box.done) {
            wait_at(tick() + 1300);
            continue;
        }
        barrier();
        if (box.mode == rt::stop) {
            finish(0, 0);
            for (;;) asm volatile("wfi");
        }
        if (box.mode == rt::ping) {
            // 台架核对空闲的两个方向。只消费本次发送的消息。
            if (reg(0x7094068) & 15) {
                box.notified = reg(0x7094078);
                reg(0x7094024) = 1u << 4;
                reg(0x3004074) = box.notified + 1;
            }
            finish(0, 0);
            continue;
        }
        exchange();
    }
}
