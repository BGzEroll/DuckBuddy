#pragma once
#include <stdint.h>

namespace bus {
constexpr unsigned MaxServos = 15;
constexpr unsigned MaxTx = 8 + MaxServos * 7;
extern uint8_t tx[MaxTx];
struct Completion {
    uint32_t cycles;
    uint16_t count;
    bool timeout;
    bool line_error;
};
void init(unsigned baud);
void set_baud(unsigned baud);
void start(unsigned size, unsigned response_bytes, unsigned devices);
void wait_us(unsigned delay);
bool pending();
Completion finish();
uint8_t byte(unsigned offset);
void periodic(unsigned hz);
bool tick_pending();
bool take_tick();
void uart_irq();
void timer_irq();

#if PROFILE
struct Metrics {
    uint32_t start, dma_end, tx_end, end;
    uint32_t uart_count, uart_cycles, uart_peak, dma_count, dma_cycles, dma_peak;
    uint32_t timer_count, timer_cycles, timer_peak;
};
extern Metrics metrics;
#if BENCH
extern uint32_t de_high, de_low;
#endif
void dma_irq();
#endif
} // namespace bus
