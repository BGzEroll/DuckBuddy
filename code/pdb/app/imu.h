#pragma once
#include "../../protocol/snapshot.h"

namespace imu
{
    // SYSCLK/APB 已设为 64 MHz。初始化一次，返回 WHO_AM_I 是否匹配。
    bool init();
    void timer_irq();
    void dma_irq();
    extern volatile uint32_t spi_errors;
    extern uint32_t overflows, time_errors;
    extern bool axes_timed, fusion_timed;
    bool pending();
    void process(); // 前台单次最多解析一个 FIFO 批次，不等待硬件
    float tick_us();

    // 首次发布前为 nullptr。在同一次 ISR 中使用，或在主循环下次 process() 前使用。
    const six_axis *get_axes();
    const fusion *get_fusion();
} // namespace imu
