#include "stm32g031xx.h"
#include "stream.h"
#include <string.h>

namespace {
constexpr unsigned period = 64000000 / POLL_HZ;
constexpr unsigned cs = 1 << 4;
constexpr uint8_t tx[1 + 7 * FIFO_WORDS] = {0xf8};
alignas(4) uint8_t rx[sizeof tx];
enum Transaction { Idle, Fifo, Clock };
Transaction busy;
constexpr uint8_t clock_tx[5] = {0xc0};
uint32_t started;
uint32_t reference;
Latency *probe;

void delay_ms(unsigned ms) {
    const uint32_t start = TIM2->CNT;
    while (TIM2->CNT - start < ms * 64000) {}
}

// 仅初始化时使用同步寄存器访问
uint8_t reg(uint8_t addr, uint8_t value = 0) {
    auto dr = reinterpret_cast<volatile uint8_t *>(&SPI1->DR);
    GPIOA->BRR = cs;
    *dr = addr;
    *dr = value;
    while (!(SPI1->SR & SPI_SR_RXNE)) {}
    (void)*dr;
    while (!(SPI1->SR & SPI_SR_RXNE)) {}
    uint8_t result = *dr;
    while (SPI1->SR & SPI_SR_BSY) {}
    GPIOA->BSRR = cs;
    return result;
}

uint8_t read(uint8_t addr) { return reg(addr | 0x80); }
}

volatile uint8_t who;
void start_imu() {
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC->APBENR2 |= RCC_APBENR2_SPI1EN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    GPIOA->BSRR = cs;
    GPIOA->OSPEEDR |= 0xff00;
    GPIOA->MODER = (GPIOA->MODER & ~0xff00u) | 0xa900; // PA4 CS, PA5..7 AF0
    SPI1->CR2 = SPI_CR2_FRXTH | (7 << SPI_CR2_DS_Pos);
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSI | SPI_CR1_SSM | SPI_CR1_BR_1
              | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_SPE;
    who = read(0x0f);
    if (who != 0x70) return;
    reg(0x01, 4);  // SW_POR，重新加载出厂参数
    delay_ms(30);
    reg(0x12, 0x44); // BDU, IF_INC
    fine = read(0x4f);
    tick_us = 1e6f / (46080 * (1 + 0.0013f * fine));
    reg(0x17, 2); // ±8 g
    reg(0x15, 3); // ±1000 dps
    reg(0x50, 0x40); // timestamp
    reg(0x01, 0x80);
    reg(0x44, 0x32); // game rotation, gravity, bias
    reg(0x5e, (read(0x5e) & ~0x38) | (5 << 3)); // 480 Hz
    reg(0x04, read(0x04) | 2);
    reg(0x66, 2);
    reg(0x01, 0);
    reg(0x09, 0x99); // gyro + accel BDR 960 Hz
    reg(0x0a, 0x46); // continuous, DEC_TS_BATCH = 1
    reg(0x10, 9);
    reg(0x11, 9);

    DMAMUX1_Channel0->CCR = 16; // SPI1_RX
    DMAMUX1_Channel1->CCR = 17; // SPI1_TX
    DMA1_Channel1->CPAR = DMA1_Channel2->CPAR = uint32_t(&SPI1->DR);
    DMA1_Channel1->CMAR = uint32_t(rx);

    SPI1->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CCR1 = TIM2->CNT + period;
    TIM2->SR = 0;
    TIM2->DIER = TIM_DIER_CC1IE;
}

static void transfer(Transaction type, const uint8_t *command, unsigned len) {
    busy = type;
    DMA1_Channel2->CMAR = uint32_t(command);
    DMA1_Channel1->CNDTR = DMA1_Channel2->CNDTR = len;
    GPIOA->BRR = cs;
    DMA1_Channel1->CCR = DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
    DMA1_Channel2->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;
}

void timer_irq() {
    uint32_t begin = TIM2->CNT;
    TIM2->SR = 0;
    TIM2->CCR1 += period;
    if (busy != Idle) {
        stats.errors++;
        return;
    }
    started = begin;
    transfer(Fifo, tx, sizeof tx);
    stats.active += TIM2->CNT - begin;
}

void dma_irq() {
    uint32_t begin = TIM2->CNT;
    GPIOA->BSRR = cs;
    uint32_t flags = DMA1->ISR;
    DMA1_Channel1->CCR = DMA1_Channel2->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
    Transaction done = busy;
    busy = Idle;
    if (flags & DMA_ISR_TEIF1) {
        stats.errors++;
        return;
    }
    if (done == Fifo) {
        uint32_t cycles = begin - started;
        stats.dma_cycles += cycles;
        if (cycles > stats.max_dma) stats.max_dma = cycles;
        uint32_t axes = stats.axes, fusion = stats.fusion;
        parse_fifo(rx+1);
        // 用同一 IMU 的实时计数器抽测从 FIFO 时间戳到发布后的时差。
        if (fusion != stats.fusion && stats.fusion % 11 == 0) {
            probe = &stats.fusion_age;
            reference = uint32_t(latest_fusion.ticks);
            transfer(Clock, clock_tx, sizeof clock_tx);
        } else if (axes != stats.axes && stats.axes % 13 == 0) {
            probe = &stats.six_age;
            reference = uint32_t(latest_axes.ticks);
            transfer(Clock, clock_tx, sizeof clock_tx);
        }
        if (++stats.bursts == POLL_HZ) {
            report();
            stats = {};
        }
    } else {
        uint32_t now;
        memcpy(&now, rx+1, 4);
        uint32_t age = now - reference;
        probe->count++;
        probe->sum += age;
        if (age > probe->peak) probe->peak = age;
    }
    uint32_t elapsed = TIM2->CNT - begin;
    stats.active += elapsed;
    if (elapsed > stats.max_work) stats.max_work = elapsed;
}
