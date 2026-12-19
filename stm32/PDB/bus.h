#pragma once
#include <stdint.h>

namespace bus {
constexpr unsigned MaxServos = 15;
constexpr unsigned MaxTx = 8 + MaxServos * 7;
// 飞特协议 LEN 最大 255，整帧另有 4 字节。支持整组读取 HD 寄存器 0…86。
constexpr unsigned MaxFrame = 259;
constexpr unsigned MaxResponse = 1418;
// Profile 保留整帧回显供 SWD 核对。常规网关每批最多 420 B 应答 + 23 B 请求。
constexpr unsigned MaxRx = PROFILE ? MaxResponse : 448;
extern uint8_t tx[MaxFrame];
struct Completion {
    uint32_t cycles;
    uint16_t count;
    bool timeout;
    bool line_error;
};
void init(unsigned baud);
void set_baud(unsigned baud);
void start(const uint8_t *packet, unsigned size, unsigned reply_size, unsigned devices);
extern uint8_t rx[MaxRx];
extern uint32_t stamps[MaxServos];
unsigned received();
void rx_irq();
void write_periodic(unsigned hz);
bool take_write();
void wait_us(unsigned delay);
constexpr unsigned GrantSize = 288;
void listen();
void respond(const uint8_t *packet, unsigned length);
// 前台唤醒提示。只在消费事件前清除，具体事件由包序号和定时标志保存。
inline volatile bool notified;
bool pending();
Completion finish();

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
struct RxMetrics {
    uint32_t calls, cycles, peak;
};
extern RxMetrics rx_metrics;
#if BENCH
extern uint32_t de_high, de_low;
#endif
void dma_irq();
#endif
} // namespace bus
