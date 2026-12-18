#include "stm32g031xx.h"
#include "imu.h"
#include "control.h"
#include "bus.h"
#if TELEMETRY && !BENCH
#include "diagnostics.h"
#endif
#if BENCH
void bench_process();
#endif
#if TELEMETRY
#include "stream.h"
#endif

extern "C" {
extern uint32_t _load, _data, _edata, _bss, _ebss, _stack;
void reset();
}
namespace imu {
void timer_irq();
void dma_irq();
}

#if TEST_LOAD
// 仅测量固件，997 Hz 使负载相位相对 TIM2 缓慢滑动。
static volatile bool work_due;
static void occupy(unsigned us) {
    uint32_t start = TIM2->CNT;
    while (TIM2->CNT - start < us * 64) {}
}
static void load_irq() {
    occupy(TEST_LOAD == 1 ? 20 : 55);
    work_due = true;
    imu::stats->load_irqs++;
}
#endif

static void fault() {
    for (;;) __WFI();
}

using Handler = void (*)();
__attribute__((section(".vectors"), used))
static const Handler vectors[48] = {
    reinterpret_cast<Handler>(&_stack), reset, fault, fault,
    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, fault,
    nullptr, nullptr, fault,
#if TEST_LOAD
    load_irq,
#else
    fault,
#endif
    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
    nullptr, imu::dma_irq, bus::rx_irq,
#if PROFILE
    bus::dma_irq,
#else
    nullptr,
#endif
    nullptr, nullptr, nullptr, imu::timer_irq,
    bus::timer_irq, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
    nullptr, nullptr, nullptr, nullptr, bus::uart_irq,
};

void reset() {
    auto src = &_load;
    for (auto p = &_data; p < &_edata;) *p++ = *src++;
    for (auto p = &_bss; p < &_ebss;) *p++ = 0;

#if PROFILE
    for (volatile uint32_t *p = &_ebss; p < (uint32_t *)__get_MSP(); ++p) *p = 0xa55a3cc3;
#endif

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
    servo::init();
#if !BENCH
    static_assert(SERVO_COUNT <= servo::max_count);
    uint8_t ids[servo::max_count];
    for (unsigned i = 0; i < SERVO_COUNT; i++) ids[i] = SERVO_ID + i;
    if (!control::init(ids, SERVO_COUNT, SERVO_HZ, WRITE_HZ)) fault();
#endif
#if TEST_LOAD
    SysTick_Config(64000000 / 997);
    NVIC_SetPriority(SysTick_IRQn, 0);
#endif
    for (;;) {
#if BENCH == 2
        bench_process();
#elif BENCH
        servo::process();
        bench_process();
#else
        if (control::pending()) {
            auto event = control::process();
            // 收到完整组时可在这里更新目标。默认只读，只有显式 enable 才发送目标。
            control::dispatch();
#if TELEMETRY
            if (event == control::Event::feedback || event == control::Event::error)
                diagnostics::update(event == control::Event::feedback);
#else
            (void)event;
#endif
        }
#endif
        imu::process();
#if TEST_LOAD
        if (work_due) {
            work_due = false;
            occupy(TEST_LOAD == 1 ? 65 : 165);
        }
#endif
        // 所有前台任务共用一次 WFI，PRIMASK 下的 pending 也能唤醒内核。
        __disable_irq();
        if (!imu::pending()
#if BENCH
            && !servo::pending() && !bus::tick_pending()
#else
            && !control::pending()
#endif
#if TEST_LOAD
            && !work_due
#endif
        ) {
#if TELEMETRY
            uint32_t sleep = TIM2->CNT;
#endif
            __DSB();
            __WFI();
#if TELEMETRY
            imu::stats->idle += TIM2->CNT - sleep;
            ++imu::stats->wakeups;
#endif
        }
        __enable_irq();
    }
}
