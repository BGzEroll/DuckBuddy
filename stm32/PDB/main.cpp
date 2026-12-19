#include "stm32g031xx.h"
#include "imu.h"
#include "transport.h"
#include "bus.h"

extern "C" {
extern uint32_t _load, _data, _edata, _bss, _ebss, _stack;
void reset();
}
namespace imu {
void timer_irq();
void dma_irq();
}

static void fault() {
    for (;;) __WFI();
}

using Handler = void (*)();
__attribute__((section(".vectors"), used))
static const Handler vectors[48] = {
    reinterpret_cast<Handler>(&_stack), reset, fault, fault,
    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, fault,
    nullptr, nullptr, fault, fault,
    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
    nullptr, imu::dma_irq, bus::rx_irq, nullptr,
    nullptr, nullptr, nullptr, imu::timer_irq,
    bus::timer_irq, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
    nullptr, nullptr, nullptr, nullptr, bus::uart_irq,
};

void reset() {
    auto src = &_load;
    for (auto p = &_data; p < &_edata;) *p++ = *src++;
    for (auto p = &_bss; p < &_ebss;) *p++ = 0;

    // 等待 IMU 上电 50 ms，期间保持 HSI16 和 SWD。
    SysTick->LOAD = 800000 - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_CLKSOURCE_Msk;
    while (!(SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)) {}
    SysTick->CTRL = 0;

    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_DBG_SWEN |
                 FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_LATENCY_1;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != 2) {}
    // HSI16 × 8 / 2 = 64 MHz
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI | (8 << RCC_PLLCFGR_PLLN_Pos)
                 | RCC_PLLCFGR_PLLR_0 | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}
    RCC->CFGR = RCC_CFGR_SW_1;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLLRCLK) {}

    if (!imu::init()) fault();
    bus::init();
    transport::init();
    for (;;) {
        if (transport::pending()) transport::process();
        imu::process();
        // 所有前台任务共用一次 WFI，PRIMASK 下的 pending 也能唤醒内核。
        __disable_irq();
        if (!imu::pending() && !transport::pending()) {
            __DSB();
            __WFI();
        }
        __enable_irq();
    }
}
