// Diagnostic APP only. Match firmware/imu-feetech/src/main.rs at d958628a.
// Read acceleration separately: the upstream 15-byte packet omits it.
#include "imu.h"
#include "stm32g031xx.h"
#include "timebase.h"
#include <cstring>

namespace imu {
volatile uint32_t spi_errors;
uint32_t overflows, time_errors;
namespace {
struct report {
  uint32_t magic, sequence, diagnostic, stamp;
  uint8_t gyro[6], xyz_half[6], accel[6], regs[14];
  uint8_t baseline[10][6], baseline_cfg[4];
  uint32_t baseline_count;
};
static_assert(sizeof(report) == 116);
report data;
uint32_t last_poll;
constexpr unsigned cs = 1 << 4;
void delay(unsigned ms) {
  auto start = TIM2->CNT;
  while (TIM2->CNT - start < ms * 64000u) {
  }
}
uint8_t exchange(uint8_t value) {
  auto dr = reinterpret_cast<volatile uint8_t *>(&SPI1->DR);
  *dr = value;
  auto begin = TIM2->CNT;
  while (!(SPI1->SR & SPI_SR_RXNE)) {
    if (TIM2->CNT - begin > 6400) {
      ++spi_errors;
      return 0;
    }
  }
  return *dr;
}
void read_block(uint8_t addr, uint8_t *out, unsigned size) {
  GPIOA->BRR = cs;
  exchange(addr | 0x80);
  while (size--)
    *out++ = exchange(0);
  GPIOA->BSRR = cs;
}
uint8_t read(uint8_t addr) {
  uint8_t v;
  read_block(addr, &v, 1);
  return v;
}
void write(uint8_t addr, uint8_t v) {
  GPIOA->BRR = cs;
  exchange(addr);
  exchange(v);
  GPIOA->BSRR = cs;
}
void power_reset() {
  write(1, 4); // IMU stays powered across an IAP reboot
  delay(30);
}
void baseline() {
  // Independent check with only the default ±2 g accelerometer, no FIFO/SFLP.
  write(0x12, 0x44);
  write(0x10, 6);
  delay(100);
  const uint8_t regs[] = {0x10, 0x11, 0x17, 0x18};
  for (unsigned i = 0; i < 4; ++i)
    data.baseline_cfg[i] = read(regs[i]);
  uint8_t discard[6];
  read_block(0x28, discard, 6);
  for (auto &row : data.baseline) {
    auto start = TIM2->CNT;
    while (!(read(0x1e) & 1))
      if (TIM2->CNT - start > 2000000)
        return;
    read_block(0x28, row, 6);
    ++data.baseline_count;
  }
}
} // namespace

bool init() {
  data.magic = 0x41424131;
  data.diagnostic = 0x80000000; // never a valid production snapshot
  RCC->APBENR2 |= RCC_APBENR2_SPI1EN;
  GPIOA->BSRR = cs;
  GPIOA->OSPEEDR |= 0xff00;
  GPIOA->MODER = (GPIOA->MODER & ~0xff00u) | 0xa900;
  SPI1->CR2 = SPI_CR2_FRXTH | (7 << SPI_CR2_DS_Pos);
  SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_BR_1 |
              SPI_CR1_BR_0 | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_SPE;
  if (read(0x0f) != 0x70)
    return false;
  power_reset();
  baseline();
  power_reset();

  // Upstream configure(): Mode 3, 4 MHz, ±4 g / ±500 dps, 120 Hz.
  if (read(0x0f) != 0x70)
    return false;
  write(0x12, 1);
  for (unsigned i = 0; i < 50; ++i) {
    delay(1);
    if (!(read(0x12) & 1))
      break;
  }
  delay(5);
  write(0x12, 0x44);
  write(0x17, 1);
  write(0x15, 2);
  write(1, 0x80);
  write(0x44, read(0x44) | 2);
  write(0x5e, (read(0x5e) & ~0x38) | (3 << 3));
  write(4, read(4) | 2);
  write(0x66, 2);
  write(1, 0);
  write(0x0a, 6);
  write(0x10, 6);
  write(0x11, 6);
  read_block(0x0f, data.regs, 11);
  read_block(0x73, data.regs + 11, 3);
  SysTick_Config(64000);
  return data.regs[0] == 0x70 && !spi_errors;
}
void process() {
  if (TIM2->CNT - last_poll < 256000 || data.regs[0] != 0x70)
    return;
  last_poll = TIM2->CNT;
  uint8_t status[2];
  read_block(0x1b, status, 2);
  if (status[1] & 0x40)
    ++overflows;
  unsigned count = status[0] | ((status[1] & 1u) << 8);
  bool fresh = false;
  for (unsigned i = 0; i < count && i < 16; ++i) {
    uint8_t word[7];
    read_block(0x78, word, 7);
    if ((word[0] >> 3) == 0x13) {
      memcpy(data.xyz_half, word + 1, 6);
      fresh = true;
    }
  }
  if (fresh) {
    read_block(0x22, data.gyro, 6);
    read_block(0x28, data.accel, 6);
    data.stamp = clock64::now();
    ++data.sequence;
  }
}
void diagnostic(uint8_t *out) { memcpy(out, &data, sizeof data); }
const six_axis *get_axes() { return nullptr; }
const fusion *get_fusion() { return nullptr; }
bool pending() { return false; }
void timer_irq() {}
void dma_irq() {}
} // namespace imu
