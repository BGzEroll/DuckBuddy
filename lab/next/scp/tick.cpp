#include "schedule.h"
// 离线构建。没有 UART、PMIC、DMA 或 GPIO 访问，未接入任何实板加载流程。
static state &shared = *reinterpret_cast<state *>(0x40026000);
static schedule tasks;
static volatile word &reg(word a) { return *reinterpret_cast<volatile word *>(a); }
static void arm() {
    reg(0xe0004004) = ~0u;
    auto hi = reg(0xe000bffc), now = reg(0xe000bff8);
    if (hi != reg(0xe000bffc)) {
        hi = reg(0xe000bffc);
        now = reg(0xe000bff8);
    }
    reg(0xe0004000) = tasks.due;
    reg(0xe0004004) = hi + (tasks.due < now && now - tasks.due > 0x80000000u);
}
extern "C" __attribute__((interrupt("machine"), aligned(64))) void interrupt() {
    word cause;
    asm volatile("csrr %0,mcause" : "=r"(cause));
    if ((cause >> 31) && (cause & 255) == 7) {
        auto t = reg(0xe000bff8);
        tasks.advance(shared, t);
        arm();
        service(shared, t);
    } else {
        shared.fault = cause;
        for (;;)
            asm volatile("wfi");
    }
}
extern "C" void run() {
    asm volatile("csrw mtvec,%0" ::"r"(interrupt));
    auto *line = reinterpret_cast<volatile unsigned char *>(0xe0801000 + 7 * 4);
    line[2] = 0;
    line[3] = 255;
    line[1] = 1;
    tasks.phase = 0;
    tasks.due = reg(0xe000bff8) + schedule::step;
    arm();
    fifo::store(&shared.ready, 0xe902);
    asm volatile("csrsi mstatus,8" ::: "memory");
    for (;;)
        asm volatile("wfi" ::: "memory");
}
