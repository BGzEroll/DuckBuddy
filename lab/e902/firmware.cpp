#include "mail.h"
static volatile Box &m = *reinterpret_cast<volatile Box *>(0x40026000);
static inline volatile u32 &reg(u32 a) { return *reinterpret_cast<volatile u32 *>(a); }
static inline u32 cycles() {
    u32 t;
    asm volatile("csrr %0,mcycle" : "=r"(t));
    return t;
}
static inline u32 now() { return reg(0xe000bff8); }
static inline void fence() { asm volatile("fence" ::: "memory"); }
static volatile bool pending;
static u32 due;
constexpr u32 step = 2600;
static void arm() {
    reg(0xe0004004) = ~0U;
    reg(0xe0004000) = due;
    u32 hi = reg(0xe000bffc), t = now();
    reg(0xe0004004) = hi + (due < t && t - due > 0x80000000u);
}
extern "C" __attribute__((interrupt("machine"), aligned(64))) void interrupt() {
    u32 cause;
    asm volatile("csrr %0,mcause" : "=r"(cause));
    if ((cause >> 31) && (cause & 255) == 7) {
        u32 delay = now() - due;
        due += step;
        arm();
        ++m.periods;
        m.total_late += delay;
        if (delay > m.maxlate)
            m.maxlate = delay;
        if (delay >= step)
            ++m.missed;
        ++m.hist[delay < 63 ? delay : 63];
    } else if ((cause >> 31) && (cause & 255) == 39) {
        if (reg(0x7094060) & 15) {
            u32 token = reg(0x7094070);
            (void)token;
        }
        reg(0x7094024) = 1;
        ++m.bells;
        pending = true;
    } else {
        m.fault = cause;
        for (;;)
            asm volatile("wfi");
    }
}
static void enable(u32 line, unsigned char priority) {
    auto irq = reinterpret_cast<volatile unsigned char *>(0xe0801000 + 4 * line);
    irq[2] = 0;
    irq[3] = priority;
    irq[1] = 1;
}
extern "C" void run() {
    asm volatile("csrw mtvec,%0" ::"r"(interrupt));
    enable(7, 0xff);
    enable(39, 0x80);
    reg(0x7094020) = 1;
    m.start_tick = now();
    m.start_cycle = cycles();
    due = m.start_tick + step;
    arm();
    fence();
    m.ready = 0xe902;
    for (;;) {
        asm volatile("csrci mstatus,8" ::: "memory");
        if (!pending)
            asm volatile("wfi" ::: "memory");
        asm volatile("csrsi mstatus,8" ::: "memory");
        if (!pending)
            continue;
        pending = false;
        fence();
        u32 seq = m.seq;
        for (u32 i = 0; i < m.words; i++)
            m.b[i] = m.a[i] ^ seq;
        m.tick = now();
        m.cycle = cycles();
        fence();
        m.done = seq;
        fence();
        reg(0x3004074) = 1;
    }
}
