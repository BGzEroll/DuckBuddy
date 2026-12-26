#pragma once
#include <cstdint>
struct fake_serial { uint32_t ISR,CR1,CR3,BRR,TDR,RDR; } port;
struct fake_gpio { uint32_t MODER,OSPEEDR,PUPDR,AFR[2]; } gpio;
struct fake_clock { uint32_t IOPENR,APBENR1,PLLCFGR,CR,CFGR,ACR,KR; } clock_regs;
struct counter {
    uint32_t value;
    operator uint32_t() { value+=16; return value; }
};
struct { counter CNT; } timer;
#define GPIOA (&gpio)
#define USART2 (&port)
#define TIM2 (&timer)
#define RCC (&clock_regs)
#define FLASH (&clock_regs)
#define IWDG (&clock_regs)
enum {
  USART_ISR_TC=64, USART_ISR_RXNE_RXFNE=32, USART_ISR_ORE=8, USART_ISR_NE=4,
  USART_ISR_FE=2, RCC_CSR_SFTRSTF=1u<<28, USART_CR1_RE=4, USART_CR1_TE=8, USART_CR1_UE=1,
  USART_CR3_DEM=1, RCC_IOPENR_GPIOAEN=1, RCC_APBENR1_USART2EN=1,
  FLASH_ACR_LATENCY=7, FLASH_ACR_DBG_SWEN=8, FLASH_ACR_PRFTEN=16, FLASH_ACR_ICEN=32,
  FLASH_ACR_LATENCY_1=2, RCC_PLLCFGR_PLLSRC_HSI=2, RCC_PLLCFGR_PLLN_Pos=8,
  RCC_PLLCFGR_PLLR_0=1, RCC_PLLCFGR_PLLREN=1,RCC_CR_PLLON=1,RCC_CR_PLLRDY=1,
  RCC_CFGR_SW_1=2,RCC_CFGR_SWS=8,RCC_CFGR_SWS_PLLRCLK=8
};
inline bool barrier;
inline void __DSB(){barrier=true;}
struct reset_requested {};
[[noreturn]] inline void NVIC_SystemReset(){throw reset_requested{};}
