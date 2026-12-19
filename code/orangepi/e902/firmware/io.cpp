#include "../shared.h"
using rt::u32;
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
inline void fence() { asm volatile("fence" ::: "memory"); }
volatile bool timer, rx, bell;
alignas(4) u8 tx[pdb::max_request], wire[4096], data[1420];
volatile u32 got, sent, length;
u32 sleeping;
void alarm(u32 at) {
    reg(0xe0004004) = ~0u;
    reg(0xe0004000) = at;
    u32 now = tick();
    reg(0xe0004004) = reg(0xe000bffc) + (at < now && now - at > 0x80000000u);
}
void fill() {
    u32 space = 64 - uart(0x80), i = sent;
    while (i < length && space--) uart(0) = tx[i++];
    sent = i;
    uart(4) = i < length ? 7 : 5;
}
extern "C" __attribute__((interrupt("machine"), aligned(64))) void handler() {
    u32 c;
    asm volatile("csrr %0,mcause" : "=r"(c));
    if ((c >> 31) && (c & 255) == 7) {
        reg(0xe0004004) = ~0u;
        timer = true;
        ++box.timer_irq;
    } else if ((c >> 31) && (c & 255) == 39) {
        if (reg(0x7094060) & 15) {
            u32 token = reg(0x7094070);
            (void)token;
        }
        reg(0x7094024) = 1;
        bell = true;
        ++box.bell_irq;
    } else if ((c >> 31) && (c & 255) == 29) {
        unsigned cause = uart(8) & 15;
        if (cause == 2) {
            fill();
            ++box.tx_irq;
        } else {
            if (cause == 1) return;
            if (cause == 7) {
                u32 status = uart(0x7c);
                (void)status;
            }
            if (uart(0x14) & 0x1e) ++box.irq_errors;
            unsigned n = uart(0x84), i = got;
            while (n--) {
                u8 x = uart(0);
                if (i < sizeof wire) wire[i++] = x;
            }
            got = i;
            rx = true;
            ++box.rx_irq;
        }
    } else {
        box.fault = c;
        asm volatile("csrr %0,mepc" : "=r"(c));
        box.pc = c;
        for (;;) asm volatile("wfi");
    }
}
// 仅外设和比较事件唤醒。关全局中断后检查事件，避免睡过已到的 IRQ。
void wait_event() {
    asm volatile("csrci mstatus,8" ::: "memory");
    if (!timer && !bell && !rx) {
        u32 t = cycles();
        asm volatile("wfi" ::: "memory");
        sleeping += cycles() - t;
        asm volatile("csrsi mstatus,8" ::: "memory");
    }
    asm volatile("csrsi mstatus,8" ::: "memory");
}
void notify() {
    fence();
    if ((reg(0x3004064) & 15) < 8) reg(0x3004074) = 1;
}
u32 exchange(pdb::Command op, unsigned seq, unsigned size) {
    got = sent = 0;
    rx = timer = false;
    length = size;
    uart(0) = tx[0];
    sent = 1;
    box.last_tx = tick();
    fill();
    alarm(box.last_tx + 1300000);
    unsigned n = 0, scanned = 0;
    u32 ends[129];
    for (auto &v : ends) v = 0;
    while (!timer) {
        wait_event();
        if (bell) bell = false;
        if (!rx) continue;
        rx = false;
        fence();
        n = got;
        if (n < pdb::min_frame) continue;
        // 只在新字节出现完整帧头后检查候选结尾。CRC 最终判定完成。
        while (scanned + 4 <= n) {
            unsigned i = scanned++;
            if (wire[i] != pdb::magic || wire[i + 1] != pdb::reply_tag) continue;
            unsigned len = wire[i + 2] + 128u * wire[i + 3];
            if (len >= pdb::min_frame && len <= pdb::max_frame && i + len <= sizeof wire)
                ends[(i + len) >> 5] |= 1u << ((i + len) & 31);
        }
        if (ends[n >> 5] & (1u << (n & 31))) {
            for (unsigned i = n > pdb::max_frame ? n - pdb::max_frame : 0; i <= n - pdb::min_frame; i++) {
                if (wire[i] != pdb::magic || wire[i + 1] != pdb::reply_tag ||
                    i + wire[i + 2] + 128u * wire[i + 3] != n)
                    continue;
                unsigned used = pdb::decode(data, wire + i, n - i, op, seq);
                if (used) {
                    uart(4) = 0;
                    reg(0xe0004004) = ~0u;
                    return used;
                }
            }
        }
    }
    uart(4) = 0;
    return 0;
}
void enable(unsigned line, u8 prio) {
    irq(line, 2) = 0;
    irq(line, 3) = prio;
    irq(line, 1) = 1;
}
} // namespace
extern "C" void run() {
    asm volatile("csrw mtvec,%0" ::"r"(handler));
    uart(4) = 0;
    uart(8) = 0x77;
    enable(7, 0xc0);
    enable(29, 0xff);
    enable(39, 0x80);
    reg(0x7094020) = 1;
    asm volatile("csrsi mstatus,8" ::: "memory");
    box.ready = 0xe902;
    for (;;) {
        if (!timer && !bell && rt::get(box.request) == box.done) wait_event();
        bell = false;
        unsigned id = rt::get(box.request);
        if (id != box.done) {
            box.now = tick();
            if (box.mode == rt::once && !box.running && box.size <= sizeof tx) {
                rt::copy_in(tx, box.tx, box.size);
                box.length = exchange(pdb::Command(box.op), box.seq, box.size);
                rt::copy_out(box.rx, data, box.length);
                timer = false;
            } else if (box.mode == rt::start && box.base_size <= 22 && box.base_size >= 8) {
                box.next = tick() + rt::period;
                box.running = rt::active;
                timer = false;
                alarm(box.next);
            } else if (box.mode == rt::stop) {
                reg(0xe0004004) = ~0u;
                box.running = rt::idle;
                timer = false;
            }
            rt::put(box.done, id);
            notify();
        }
        if (!timer || box.running != rt::active) continue;
        timer = false;
        rt::Telemetry meta;
        meta.scheduled = box.next;
        meta.tick = box.tick + 1;
        rt::put(box.tick, meta.tick);
        sleeping = 0;
        u32 begin = cycles();
        unsigned n = rt::prepare(box, meta.tick, tx, meta);
        meta.wire_size = n;
        unsigned length = exchange(pdb::Exchange, meta.tick, n);
        meta.started = box.last_tx;
        meta.finished = tick();
        meta.busy = cycles() - begin - sleeping;
        meta.size = length <= sizeof(rt::Feedback::data) ? length : 0;
        timer = false;
        if (!meta.size || data[pdb::reply::status]) {
            box.status = meta.size ? data[pdb::reply::status] : 255;
            box.running = rt::error;
        } else {
            box.next += rt::period;
            if (int(box.next - tick()) <= 0) {
                ++box.skipped;
                box.next += rt::period;
            }
            alarm(box.next);
        }
        rt::publish(box, meta, data);
        notify();
    }
}
