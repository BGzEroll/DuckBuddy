#include "stm32g031xx.h"
#include "stream.h"
#include "timebase.h"

namespace imu {

volatile uint32_t spi_errors;
uint32_t overflows, time_errors;
static float tick_duration_us;
static bool wait_spi(uint32_t mask, bool set) {
  uint32_t start = TIM2->CNT;
  while (bool(SPI1->SR & mask) != set) {
    if (TIM2->CNT - start >= 6400) {
      ++spi_errors;
      GPIOA->BSRR = 16;
      return false;
    }
  }
  return true;
}
float tick_us() { return tick_duration_us; }

namespace {
constexpr unsigned period = (64000000 + 4800) / 9600;
constexpr unsigned cs = 1 << 4;
constexpr uint8_t tx[1 + 7 * fifo_words] = {0xf8};
constexpr uint8_t status_tx[3] = {0x9b};

struct alignas(4) Buffer {
  uint8_t bytes[sizeof tx];
};
Buffer fifo[2];
uint8_t aux[sizeof status_tx];
enum Request : uint8_t { Idle, Fifo, Status };
volatile Request busy, reply;
volatile uint32_t produced, consumed;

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
  if (!wait_spi(SPI_SR_RXNE, true))
    return 0;
  (void)*dr;
  if (!wait_spi(SPI_SR_RXNE, true))
    return 0;
  uint8_t result = *dr;
  wait_spi(SPI_SR_BSY, false);
  GPIOA->BSRR = cs;
  return result;
}

uint8_t read(uint8_t addr) { return reg(addr | 0x80); }
} // namespace

bool init() {
  RCC->APBENR1 |= RCC_APBENR1_TIM2EN;
  TIM2->ARR = 0xffffffff;
  TIM2->CR1 = TIM_CR1_CEN;
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
  RCC->APBENR2 |= RCC_APBENR2_SPI1EN;
  RCC->AHBENR |= RCC_AHBENR_DMA1EN;
  GPIOA->BSRR = cs;
  GPIOA->OSPEEDR |= 0xff00;
  GPIOA->MODER = (GPIOA->MODER & ~0xff00u) | 0xa900; // PA4 CS, PA5..7 AF0
  SPI1->CR2 = SPI_CR2_FRXTH | (7 << SPI_CR2_DS_Pos);
  SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSI | SPI_CR1_SSM | SPI_CR1_BR_1 |
              SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_SPE;
#ifdef NO_IMU
  return false;
#endif
  if (read(0x0f) != 0x70)
    return false;
  reg(0x01, 4); // SW_POR，重新加载出厂参数
  delay_ms(30);
  reg(0x12, 0x44); // BDU, IF_INC
  const int8_t fine = int8_t(read(0x4f));
  tick_duration_us = 1e6f / (46080 * (1 + 0.0013f * fine));
  tick_seconds = tick_duration_us * 1e-6f;
  reg(0x17, 2);    // ±8 g
  reg(0x15, 3);    // ±1000 dps
  reg(0x50, 0x40); // timestamp
  reg(0x01, 0x80);
  reg(0x44, 0x32);                            // game rotation, gravity, bias
  reg(0x5e, (read(0x5e) & ~0x38) | (5 << 3)); // SFLP 半速档
  reg(0x04, read(0x04) | 2);
  reg(0x66, 2);
  reg(0x01, 0);
  reg(0x09, 0x99); // 两路 BDR 与 ODR 同档
  reg(0x0a, 0x46); // continuous, DEC_TS_BATCH = 1
  // AN5763 §3.1/3.2，两路掉电时选择 HA01，同模式，先启动陀螺仪。
  reg(0x62, 1);
  reg(0x10, 0x10);
  reg(0x11, 0x10);
  delay_ms(1);
  reg(0x11, 0x19);
  reg(0x10, 0x19);

  if (spi_errors || read(0x17) != 2 || read(0x15) != 3)
    return false;
  DMAMUX1_Channel0->CCR = 16; // SPI1_RX
  DMAMUX1_Channel1->CCR = 17; // SPI1_TX
  DMA1_Channel1->CPAR = DMA1_Channel2->CPAR = uint32_t(&SPI1->DR);

  SPI1->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
  // 两个短 ISR 同级，避免彼此打断对 SPI 的操作。USART2 与 TIM3 使用优先级 0。
  NVIC_SetPriority(TIM2_IRQn, 1);
  NVIC_SetPriority(DMA1_Channel1_IRQn, 1);
  NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  NVIC_EnableIRQ(TIM2_IRQn);
  TIM2->CCR1 = TIM2->CNT + period;
  TIM2->SR = 0;
  TIM2->DIER = TIM_DIER_CC1IE;
  return true;
}

static inline void transfer(Request type, const uint8_t *command,
                            unsigned len) {
  busy = type;
  DMA1_Channel1->CMAR = uint32_t(type == Fifo ? fifo[produced & 1].bytes : aux);
  DMA1_Channel2->CMAR = uint32_t(command);
  DMA1_Channel1->CNDTR = DMA1_Channel2->CNDTR = len;
  GPIOA->BRR = cs;
  DMA1_Channel1->CCR =
      DMA_CCR_PL | DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
  DMA1_Channel2->CCR = DMA_CCR_PL_1 | DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;
}

void timer_irq() {
  const uint32_t begin = TIM2->CNT;
  clock64::update(begin);
  TIM2->SR = 0;
  const uint32_t due = TIM2->CCR1;
  const uint32_t next = due + period;
  TIM2->CCR1 = next;
  if (int32_t(next - TIM2->CNT) <= 0) {
    TIM2->CCR1 = TIM2->CNT + period;
    TIM2->SR = 0;
  }
  static unsigned blocked;
  if (busy != Idle) {
    if (++blocked == 2)
      ++spi_errors;
  } else
    blocked = 0;
  const unsigned queued = produced - consumed;
  if (busy == Idle && queued < 2) {
    transfer(Fifo, tx, sizeof tx);
  }
}

void dma_irq() {
  // 全双工主机，RX TC 已收完最后一个字节，确认最后的 SCK 边沿后释放 CS。
  wait_spi(SPI_SR_BSY, false);
  GPIOA->BSRR = cs;
  uint32_t flags = DMA1->ISR;
  DMA1_Channel1->CCR = DMA1_Channel2->CCR = 0;
  DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
  const Request done = busy;
  busy = Idle;
  __DMB();
  if (flags & (DMA_ISR_TEIF1 | DMA_ISR_TEIF2)) {
    ++spi_errors;
    return;
  }
  if (done == Fifo) {
    produced++;
  } else {
    reply = done;
  }
}

static void auxiliary(Request type) {
  // 不挤占下一次定时事务。按固定字节数预留补读时间。
  __disable_irq();
  if (busy == Idle && reply == Idle &&
      int32_t(TIM2->CCR1 - TIM2->CNT) > int32_t((sizeof tx + 10) * 64)) {
    if (type == Status) {
      transfer(Status, status_tx, sizeof status_tx);
    } else if (produced - consumed < 2) {
      transfer(Fifo, tx, sizeof tx);
    }
  }
  __enable_irq();
}

static void handle_reply() {
  if (reply == Status) {
    if (aux[2] & 0x40)
      ++overflows;
    unsigned level = aux[1] | ((aux[2] & 1u) << 8);
    reply = Idle;
    if (level >= fifo_words)
      auxiliary(Fifo);
  }
}

bool pending() { return produced != consumed || reply != Idle; }

void process() {
  if (reply != Idle)
    handle_reply();
  if (produced == consumed)
    return;
  __DMB();
  parse_fifo(fifo[consumed & 1].bytes + 1);
  __DMB();
  unsigned completed = ++consumed;
  if ((completed & 63) == 31)
    auxiliary(Status);
}
} // namespace imu
