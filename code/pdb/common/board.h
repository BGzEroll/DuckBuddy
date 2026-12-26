#pragma once
#include "stm32g031xx.h"
#include <stdint.h>
extern "C" {
extern uint32_t _load, _data, _edata, _bss, _ebss, _stack, _mail[];
void reset();
}
using handler = void (*)();
constexpr unsigned enter_key = 0x21415049;
inline void startup() {
  auto src = &_load;
  for (auto p = &_data; p < &_edata;)
    *p++ = *src++;
  for (auto p = &_bss; p < &_ebss;)
    *p++ = 0;
}
constexpr unsigned uart_enable = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
inline void init_uart(unsigned divider) {
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
  RCC->APBENR1 |= RCC_APBENR1_USART2EN;
  GPIOA->AFR[0] = (GPIOA->AFR[0] & ~0xfff0u) | 0x1110;
  GPIOA->OSPEEDR |= 0x3c;
  GPIOA->PUPDR = (GPIOA->PUPDR & ~0xfcu) | 0x48;
  GPIOA->MODER = (GPIOA->MODER & ~0xfcu) | 0xa8;
  USART2->CR3 = USART_CR3_DEM;
  USART2->BRR = divider;
}
inline void release_bus() {
  USART2->CR1 = 0;
  GPIOA->MODER &= ~0xcu;
}
constexpr unsigned rx_errors = USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE;
inline void feed() { IWDG->KR = 0xaaaa; }
inline void clock64_init() {
  FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_DBG_SWEN |
               FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_LATENCY_1;
  while ((FLASH->ACR & FLASH_ACR_LATENCY) != 2) {
  }
  RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI | (8 << RCC_PLLCFGR_PLLN_Pos) |
                 RCC_PLLCFGR_PLLR_0 | RCC_PLLCFGR_PLLREN;
  RCC->CR |= RCC_CR_PLLON;
  while (!(RCC->CR & RCC_CR_PLLRDY)) {
  }
  RCC->CFGR = RCC_CFGR_SW_1;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLLRCLK) {
  }
}

// 发送失败时同样保留维护意图，即使 FINISH 已提交，也不能误启 APP。
[[noreturn]] inline void enter_boot() {
  release_bus();
  _mail[0] = enter_key;
  _mail[1] = ~enter_key;
  __DSB();
  NVIC_SystemReset();
}
inline bool take_boot_request(uint32_t reason) {
  bool requested = (reason & RCC_CSR_SFTRSTF) && _mail[0] == enter_key &&
                   _mail[1] == ~enter_key;
  _mail[0] = _mail[1] = 0;
  _mail[2] = reason;
  return requested;
}
