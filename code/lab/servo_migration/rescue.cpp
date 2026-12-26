// SRAM-only, SWD mailbox. No serial commands, no periodic traffic.
#include "../../pdb/common/board.h"
namespace {
struct Mail {
  uint32_t state, rate, frame[2], status, size;
  uint8_t rx[128];
};
volatile Mail &box = *reinterpret_cast<volatile Mail *>(0x20001f00);
void fault() {
  release_bus();
  for (;;)
    __WFI();
}
__attribute__((section(".vectors"), used)) const handler vectors[] = {
    reinterpret_cast<handler>(&_stack), reset, fault, fault};
bool allowed(const uint8_t *p, unsigned rate) {
  unsigned id = p[2];
  if (rate > 1 || p[0] != 255 || p[1] != 255 || id >= 254 || id == 200 ||
      p[3] != 4)
    return false;
  uint8_t sum = 0;
  for (unsigned i = 2; i < 8; i++)
    sum += p[i];
  if (sum != 255)
    return false;
  if (p[4] == 2)
    return (p[5] == 40 && p[6] == 1) || (p[5] == 0 && p[6] == 56);
  if (p[4] != 3 || !((id >= 10 && id <= 24) || (id >= 86 && id <= 100)))
    return false;
  return (p[5] == 55 && p[6] <= 1) || (p[5] == 6 && p[6] == 1 && rate == 0);
}
unsigned transaction(const uint8_t *tx, unsigned rate) {
  if (!allowed(tx, rate))
    return 1;
  USART2->CR1 = 0;
  init_uart(rate ? 128 : 64);
  USART2->CR1=uart_enable;
  unsigned start = TIM2->CNT;
  while (TIM2->CNT - start < 64000)
    if (USART2->ISR & (rx_errors | USART_ISR_BUSY | USART_ISR_RXNE_RXFNE))
      return 2;
  unsigned sent = 0, used = 0, errors = 0;
  USART2->ICR = USART_ICR_TCCF;
  start = TIM2->CNT;
  while (TIM2->CNT - start < 64000 * 6) {
    unsigned s = USART2->ISR;
    if (s & rx_errors) {
      errors |= s & rx_errors;
      USART2->ICR = rx_errors;
    }
    if (s & USART_ISR_RXNE_RXFNE) {
      uint8_t b = USART2->RDR;
      if (used >= sizeof box.rx)
        return 4;
      box.rx[used++] = b;
    }
    if (sent < 8 && (s & USART_ISR_TXE_TXFNF))
      USART2->TDR = tx[sent++];
  }
  box.size = used;
  if (!(USART2->ISR & USART_ISR_TC) || sent != 8 || used < 8)
    return 8;
  for (unsigned i = 0; i < 8; i++)
    if (tx[i] != box.rx[i])
      return 16;
  return errors << 8;
}
} // namespace
void reset() {
  __disable_irq();
  SCB->VTOR = 0x20000000;
  clock64_init();
  RCC->APBENR1 |= RCC_APBENR1_TIM2EN;
  TIM2->ARR = ~0u;
  TIM2->CR1 = 1;
  box.state = 0x4455434b;
  for (;;) {
    if (box.state != 0x53454e44)
      continue;
    box.state = 1;
    __DMB();
    uint32_t data[] = {box.frame[0], box.frame[1]};
    box.size = 0;
    box.status = transaction(reinterpret_cast<uint8_t *>(data), box.rate);
    release_bus();
    __DMB();
    box.state = 0x444f4e45;
  }
}
