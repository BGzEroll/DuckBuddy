#pragma once
#include "../protocol/gateway.h"

namespace bus {
constexpr unsigned MaxServos = pdb::maximum;
// 飞特协议 LEN 最大 255，整帧另有 4 字节。支持整组读取 HD 寄存器 0…86。
constexpr unsigned MaxFrame = 259;
constexpr unsigned MaxResponse = pdb::max_frame;
// 单批最多 420 B 应答和 23 B 请求回显。
constexpr unsigned MaxRx = 448;
extern uint8_t tx[MaxFrame];
struct Completion {
    uint32_t cycles;
    uint16_t count;
    bool timeout;
    bool line_error;
};
void init();
void start(const uint8_t *packet, unsigned size, unsigned reply_size, unsigned devices);
extern uint8_t rx[MaxRx];
extern uint32_t stamps[MaxServos];
unsigned received();
void rx_irq();
void wait_us(unsigned delay);
constexpr unsigned GrantSize = pdb::max_request;
void listen();
void respond(const uint8_t *packet, unsigned length);
// 前台唤醒提示。只在消费事件前清除，具体事件由包序号和定时标志保存。
inline volatile bool notified;
bool pending();
Completion finish();

void uart_irq();
void timer_irq();

} // namespace bus
