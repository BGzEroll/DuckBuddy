#include "bus.h"
#include "stm32g031xx.h"

namespace bus {
uint8_t tx[87];
alignas(4) uint8_t rx[8 + MaxServos * (1 + 21)];
uint32_t stamps[MaxServos];
namespace {
unsigned part, count, offset, bit_divider;
volatile bool same_rate;
volatile unsigned packets;
volatile bool active, ready, tick, write_tick;
volatile uint16_t period, write_period;
Completion result;
constexpr unsigned rx_flags = DMA_CCR_MINC | DMA_CCR_PL_0 | DMA_CCR_EN;

void deadline(unsigned us) {
    TIM3->CCR1 = TIM3->CNT + us;
    TIM3->SR = ~TIM_SR_CC1IF;
    TIM3->DIER |= TIM_DIER_CC1IE;
}

void complete(uint32_t stamp, unsigned received, bool timeout) {
    TIM3->DIER &= ~TIM_DIER_CC1IE;
    USART2->CR1 &= ~USART_CR1_TCIE;
    DMA1_Channel3->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF3;
    active = false;
    result.cycles = stamp;
    result.count = received;
    result.timeout = timeout;
    __DMB();
    ready = true;
    notified = true;
}
} // namespace
#if PROFILE
Metrics metrics;
RxMetrics rx_metrics;
#if BENCH
uint32_t de_high, de_low;
#endif
#endif

void set_baud(unsigned baud) {
    USART2->CR1 = 0;
    bit_divider = (64000000u + baud / 2) / baud;
    USART2->BRR = bit_divider;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void init(unsigned baud) {
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    RCC->APBENR1 |= RCC_APBENR1_USART2EN;
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~0xfff0u) | 0x1110;
    GPIOA->OSPEEDR |= 0x3c;
    GPIOA->PUPDR = (GPIOA->PUPDR & ~0xfcu) | 0x48; // DE 下拉，RX 上拉
    GPIOA->MODER = (GPIOA->MODER & ~0xfcu) | 0xa8;
    DMAMUX1_Channel2->CCR = 52;
    DMAMUX1_Channel3->CCR = 53;
    DMA1_Channel3->CPAR = uint32_t(&USART2->RDR);
    DMA1_Channel4->CPAR = uint32_t(&USART2->TDR);
    NVIC_SetPriority(DMA1_Channel2_3_IRQn, 2);
    NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
    USART2->CR3 = USART_CR3_DEM | USART_CR3_DMAR | USART_CR3_DMAT;

    set_baud(baud);
    RCC->APBENR1 |= RCC_APBENR1_TIM3EN;
    TIM3->PSC = 63;
    TIM3->ARR = 0xffff;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0;
    TIM3->CR1 = TIM_CR1_CEN;
    NVIC_SetPriority(USART2_IRQn, 2);
    NVIC_SetPriority(TIM3_IRQn, 2);
    NVIC_EnableIRQ(USART2_IRQn);
    NVIC_EnableIRQ(TIM3_IRQn);
#if PROFILE
    NVIC_SetPriority(DMA1_Ch4_5_DMAMUX1_OVR_IRQn, 2);
    NVIC_EnableIRQ(DMA1_Ch4_5_DMAMUX1_OVR_IRQn);
#endif
}

void start(const uint8_t *packet, unsigned size, unsigned reply_size, unsigned devices) {
    DMA1_Channel4->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF3 | DMA_IFCR_CGIF4;
    DMA1_Channel4->CMAR = uint32_t(packet);
    DMA1_Channel4->CNDTR = size;
    USART2->RQR = USART_RQR_RXFRQ;
    USART2->ICR = USART_ICR_TCCF | USART_ICR_IDLECF | USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    packets = 0;
    part = reply_size;
    count = devices;
    offset = size + (devices ? part : 0);
    result.line_error = false;
    active = true;
    // 首段含回显和第一份状态，后续每段一包，全部直接写入连续内存。
    DMA1_Channel3->CMAR = uint32_t(rx);
    DMA1_Channel3->CNDTR = offset;
    DMA1_Channel3->CCR = rx_flags | (devices ? DMA_CCR_TCIE : 0);
    deadline(((size + part * count) * 10 * bit_divider >> 6) + 500 + 500 * devices);
    unsigned flags = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_EN;
#if PROFILE
    flags |= DMA_CCR_TCIE;
    metrics.start = TIM2->CNT;
#endif
    DMA1_Channel4->CCR = flags; // PL=00，TX 最低优先级
#if !PROFILE
    if (!devices)
#endif
        USART2->CR1 |= USART_CR1_TCIE;
}

void wait_us(unsigned us) {
    active = true;
    offset = 0;
    deadline(us);
}

bool pending() { return ready; }
Completion finish() {
    __DMB();
    ready = false;
    return result;
}
unsigned received() { return packets; }

// 通道 2 为 SPI TX，无中断。只清除本通道标志。
void rx_irq() {
    uint32_t now = TIM2->CNT;
    if (!(DMA1->ISR & DMA_ISR_TCIF3)) return;
    DMA1_Channel3->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF3;
    unsigned i = packets;
    if (i + 1 < count) {
        DMA1_Channel3->CMAR = uint32_t(rx + offset);
        DMA1_Channel3->CNDTR = part;
        DMA1_Channel3->CCR = rx_flags | DMA_CCR_TCIE;
        offset += part;
    }
    stamps[i] = now;
    __DMB();
    packets = i + 1;
    notified = true;
    if (i + 1 == count) {
        result.line_error = USART2->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE);
        complete(now, offset, false);
#if PROFILE
        metrics.end = now;
#endif
    }
#if PROFILE
    uint32_t dt = TIM2->CNT - now;
    ++rx_metrics.calls;
    rx_metrics.cycles += dt;
    if (dt > rx_metrics.peak) rx_metrics.peak = dt;
#endif
}

void uart_irq() {
    const uint32_t now = TIM2->CNT;
    USART2->ICR = USART_ICR_TCCF;
    USART2->CR1 &= ~USART_CR1_TCIE;
#if PROFILE
    metrics.tx_end = now;
#if BENCH
    if (!(GPIOA->IDR & (1u << 1))) ++de_low;
#endif
#endif
    if (active && !count) {
        // 无应答事务要等最后一个停止位，RX DMA 只负责收回显。
        result.line_error = USART2->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE);
        complete(now, offset - DMA1_Channel3->CNDTR, false);
#if PROFILE
        metrics.end = now;
#endif
    }
#if PROFILE
    uint32_t dt = TIM2->CNT - now;
    ++metrics.uart_count;
    metrics.uart_cycles += dt;
    if (dt > metrics.uart_peak) metrics.uart_peak = dt;
#endif
}

#if PROFILE
void dma_irq() {
    uint32_t now = TIM2->CNT;
    DMA1->IFCR = DMA_IFCR_CGIF4;
    metrics.dma_end = now;
#if BENCH
    if (GPIOA->IDR & (1u << 1)) ++de_high;
#endif
    uint32_t dt = TIM2->CNT - now;
    ++metrics.dma_count;
    metrics.dma_cycles += dt;
    if (dt > metrics.dma_peak) metrics.dma_peak = dt;
}
#endif

void periodic(unsigned hz) {
    TIM3->DIER &= ~TIM_DIER_CC2IE;
    tick = false;
    if (!hz) return;
    period = 1000000u / hz;
    TIM3->CCR2 = TIM3->CNT + period;
    TIM3->SR = ~TIM_SR_CC2IF;
    TIM3->DIER |= TIM_DIER_CC2IE;
}
void write_periodic(unsigned hz) {
    TIM3->DIER &= ~TIM_DIER_CC3IE;
    write_tick = same_rate = false;
    if (!hz) return;
    write_period = 1000000u / hz;
    if ((TIM3->DIER & TIM_DIER_CC2IE) && period == write_period) {
        same_rate = true;
        return;
    }
    // 写频率为读的整数分频时在同一比较时刻到期，先读后写。
    if ((TIM3->DIER & TIM_DIER_CC2IE) && write_period % period == 0)
        TIM3->CCR3 = TIM3->CCR2 + (write_period - period);
    else
        TIM3->CCR3 = TIM3->CNT + write_period;
    TIM3->SR = ~TIM_SR_CC3IF;
    TIM3->DIER |= TIM_DIER_CC3IE;
}
bool tick_pending() { return tick || write_tick; }
bool take_write() {
    if (!write_tick) return false;
    write_tick = false;
    return true;
}
bool take_tick() {
    if (!tick) return false;
    tick = false;
    return true;
}

void timer_irq() {
    uint32_t now = TIM2->CNT;
    notified = true;
    unsigned flags = TIM3->SR & TIM3->DIER;
    TIM3->SR = ~flags;
    if (flags & TIM_SR_CC2IF) {
        uint16_t next = TIM3->CCR2 + period;
        if (int16_t(next - TIM3->CNT) <= 0) next = TIM3->CNT + period;
        TIM3->CCR2 = next;
        tick = true;
        if (same_rate) write_tick = true;
    }
    if (flags & TIM_SR_CC3IF) {
        uint16_t next = TIM3->CCR3 + write_period;
        if (int16_t(next - TIM3->CNT) <= 0) next = TIM3->CNT + write_period;
        TIM3->CCR3 = next;
        write_tick = true;
    }
    if ((flags & TIM_SR_CC1IF) && active)
        complete(now, offset ? offset - DMA1_Channel3->CNDTR : 0, true);
#if PROFILE
    uint32_t dt = TIM2->CNT - now;
    ++metrics.timer_count;
    metrics.timer_cycles += dt;
    if (dt > metrics.timer_peak) metrics.timer_peak = dt;
#endif
}
} // namespace bus
