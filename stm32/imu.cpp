#include "stm32g031xx.h"
#include "stream.h"
#include <string.h>

namespace {
constexpr unsigned period = 64000000 / POLL_HZ;
constexpr unsigned cs = 1 << 4;
constexpr uint8_t tx[1 + 7 * FIFO_WORDS] = {0xf8};
constexpr uint8_t status_tx[3] = {0x9b};
#if PROFILE
constexpr uint8_t clock_tx[5] = {0xc0};
uint32_t clock_start, clock_mid;
#endif

struct alignas(4) Buffer {
    uint8_t bytes[sizeof tx];
};
Buffer fifo[2];
uint8_t aux[5];
enum Request : uint8_t { Idle, Fifo, Status, Clock };
volatile Request busy, reply;
volatile uint32_t produced, consumed;
uint32_t started;

void delay_ms(unsigned ms) {
    const uint32_t start = TIM2->CNT;
    while (TIM2->CNT - start < ms * 64000) {
    }
}

// 仅初始化时使用同步寄存器访问
uint8_t reg(uint8_t addr, uint8_t value = 0) {
    auto dr = reinterpret_cast<volatile uint8_t *>(&SPI1->DR);
    GPIOA->BRR = cs;
    *dr = addr;
    *dr = value;
    while (!(SPI1->SR & SPI_SR_RXNE)) {
    }
    (void)*dr;
    while (!(SPI1->SR & SPI_SR_RXNE)) {
    }
    uint8_t result = *dr;
    while (SPI1->SR & SPI_SR_BSY) {
    }
    GPIOA->BSRR = cs;
    return result;
}

uint8_t read(uint8_t addr) { return reg(addr | 0x80); }
} // namespace

volatile uint8_t who;
void start_imu() {
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC->APBENR2 |= RCC_APBENR2_SPI1EN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    GPIOA->BSRR = cs;
    GPIOA->OSPEEDR |= 0xff00;
    GPIOA->MODER = (GPIOA->MODER & ~0xff00u) | 0xa900; // PA4 CS, PA5..7 AF0
    SPI1->CR2 = SPI_CR2_FRXTH | (7 << SPI_CR2_DS_Pos);
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSI | SPI_CR1_SSM | SPI_CR1_BR_1 | SPI_CR1_CPOL | SPI_CR1_CPHA |
                SPI_CR1_SPE;
    who = read(0x0f);
    if (who != 0x70) return;
    reg(0x01, 4); // SW_POR，重新加载出厂参数
    delay_ms(30);
    reg(0x12, 0x44); // BDU, IF_INC
    fine = read(0x4f);
    reg(0x17, 2);    // ±8 g
    reg(0x15, 3);    // ±1000 dps
    reg(0x50, 0x40); // timestamp
    reg(0x01, 0x80);
    reg(0x44, 0x32);                            // game rotation, gravity, bias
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

    SPI1->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
    // 两个短 ISR 同级，避免彼此打断对 SPI 的操作。0 留给控制，2/3 留给通信。
    NVIC_SetPriority(TIM2_IRQn, 1);
    NVIC_SetPriority(DMA1_Channel1_IRQn, 1);
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CCR1 = TIM2->CNT + period;
    TIM2->SR = 0;
    TIM2->DIER = TIM_DIER_CC1IE;
}

static inline void transfer(Request type, const uint8_t *command, unsigned len) {
    busy = type;
    DMA1_Channel1->CMAR = uint32_t(type == Fifo ? fifo[produced & 1].bytes : aux);
    DMA1_Channel2->CMAR = uint32_t(command);
    DMA1_Channel1->CNDTR = DMA1_Channel2->CNDTR = len;
    GPIOA->BRR = cs;
    DMA1_Channel1->CCR = DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
    DMA1_Channel2->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;
}

void timer_irq() {
    const uint32_t begin = TIM2->CNT;
    TIM2->SR = 0;
    const uint32_t due = TIM2->CCR1;
    const uint32_t next = due + period;
    TIM2->CCR1 = next;
    // 若高优先级处理跨过下一比较点，重新定相，避免等 32 位计数器回绕。
    if (int32_t(next - TIM2->CNT) <= 0) {
        TIM2->CCR1 = TIM2->CNT + period;
        TIM2->SR = 0;
        stats->errors++;
    }
    stats->scheduled++;
    if (busy == Idle && produced - consumed < 2) {
        started = begin;
        transfer(Fifo, tx, sizeof tx);
    } else {
        stats->errors++;
    }
#if PROFILE
    stats->response.add(begin - due);
    stats->timer.add(TIM2->CNT - begin);
#endif
}

void dma_irq() {
#if PROFILE
    const uint32_t begin = TIM2->CNT;
    if (SPI1->SR & SPI_SR_BSY) stats->busy_end++;
#endif
    // 全双工主机，RX TC 已收完最后一个字节，确认最后的 SCK 边沿后释放 CS。
    while (SPI1->SR & SPI_SR_BSY) {
    }
    GPIOA->BSRR = cs;
    uint32_t flags = DMA1->ISR;
    DMA1_Channel1->CCR = DMA1_Channel2->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
    const Request done = busy;
    busy = Idle;
    __DMB();
    if (flags & DMA_ISR_TEIF1) {
        stats->errors++;
    } else if (done == Fifo) {
        produced++;
#if PROFILE
        stats->transfer.add(begin - started);
#endif
    } else {
#if PROFILE
        if (done == Clock) clock_mid = clock_start + (begin - clock_start) / 2;
#endif
        reply = done;
    }
#if PROFILE
    stats->irq_count++;
    stats->dma.add(TIM2->CNT - begin);
#endif
}

static void auxiliary(Request type) {
    // 不挤占下一次定时事务。最长补读为 29 µs（8 字版本 57 µs）。
    __disable_irq();
    if (busy == Idle && reply == Idle &&
        int32_t(TIM2->CCR1 - TIM2->CNT) > int32_t((sizeof tx + 10) * 64)) {
        if (type == Status) {
            transfer(Status, status_tx, sizeof status_tx);
#if PROFILE
        } else if (type == Clock) {
            clock_start = TIM2->CNT;
            transfer(Clock, clock_tx, sizeof clock_tx);
#endif
        } else if (produced - consumed < 2) {
            stats->extra++;
            started = TIM2->CNT;
            transfer(Fifo, tx, sizeof tx);
        }
    }
    __enable_irq();
}

static void handle_reply() {
    if (reply == Status) {
        stats->checks++;
        stats->level = aux[1] | ((aux[2] & 1u) << 8);
        if (stats->level > stats->backlog) stats->backlog = stats->level;
        if (aux[2] & 0x48) stats->overflow++;
        reply = Idle;
        if (stats->level >= FIFO_WORDS) auxiliary(Fifo);
#if PROFILE
    } else if (reply == Clock) {
        uint32_t raw;
        memcpy(&raw, aux + 1, 4);
        clock_pair(raw, clock_mid);
        reply = Idle;
#endif
    }
}

void run_imu() {
    uint32_t start = TIM2->CNT;
    for (;;) {
        // PRIMASK 下检查并休眠，期间到达的 NVIC pending 同样会唤醒 WFI。
        __disable_irq();
        if (produced == consumed && reply == Idle) {
            uint32_t sleep = TIM2->CNT;
            __DSB();
            __WFI();
            stats->idle += TIM2->CNT - sleep;
        }
        __enable_irq();
        if (reply != Idle) handle_reply();
        if (produced == consumed) continue;
        __DMB();
#if PROFILE
        uint32_t begin = TIM2->CNT;
#endif
        parse_fifo(fifo[consumed & 1].bytes + 1);
        __DMB();
        consumed++;
#if PROFILE
        stats->parse.add(TIM2->CNT - begin);
#endif
        ++stats->bursts;
        if ((stats->bursts & 63) == 31) auxiliary(Status);
#if PROFILE
        if ((stats->bursts & 127) == 0) auxiliary(Clock);
#endif
        if (stats->scheduled >= POLL_HZ) {
            uint32_t now = TIM2->CNT;
            stats->period = now - start;
            start = now;
            report();
        }
    }
}
