#pragma once
#include "../common/board.h"

// HSI16 下 1600 ticks 为 100 µs，单字节 8N1 占 20 µs。
inline void wait_uart(uint32_t flag) {
  const uint32_t start = TIM2->CNT;
  for (;;) {
    const uint32_t status = USART2->ISR;
    if ((status & rx_errors) || uint32_t(TIM2->CNT - start) >= 1600)
      enter_boot();
    if (status & flag)
      return;
  }
}

inline void send_reply(const uint8_t *data, unsigned size) {
  for (unsigned i = 0; i < size; ++i) {
    USART2->TDR = data[i];
    wait_uart(USART_ISR_RXNE_RXFNE);
    if (USART2->RDR != data[i])
      enter_boot();
  }
  wait_uart(USART_ISR_TC);
}
