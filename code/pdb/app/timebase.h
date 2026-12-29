#pragma once
#include "stm32g031xx.h"

namespace clock64
{
    // TIM2 每 2^26 µs 回绕。CC1 中维护最近的 32 位微秒时间，读者按邻近周期展开。
    inline volatile uint32_t anchor;
    inline void update(uint32_t cycles)
    {
        const uint32_t last = anchor;
        anchor = last + (((cycles >> 6) - last) & 0x03ffffffu);
    }
    inline uint32_t microseconds(uint32_t cycles)
    {
        const uint32_t last = anchor;
        return last + (int32_t(cycles - (last << 6)) >> 6);
    }
    inline uint32_t now()
    {
        return microseconds(TIM2->CNT);
    }
} // namespace clock64
