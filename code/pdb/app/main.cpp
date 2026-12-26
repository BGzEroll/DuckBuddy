#include "../../protocol/record.h"
#include "../../protocol/snapshot.h"
#include "../common/common.h"
#include "imu.h"
#include "timebase.h"
namespace imu {
void timer_irq();
void dma_irq();
} // namespace imu
using namespace direct;
namespace {
void fault() {
  release_bus();
  for (;;)
    __WFI();
}
void serial();
void idle();
void wake() {}
__attribute__((section(".vectors"), used))
const Handler vectors[48] = {reinterpret_cast<Handler>(&_stack),
                             reset,
                             fault,
                             fault,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             fault,
                             nullptr,
                             nullptr,
                             fault,
                             wake,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             imu::dma_irq,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             imu::timer_irq,
                             idle,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr,
                             serial};
static_assert(USART2_IRQn == 28);
Packet pkt;
uint8_t rx[max_wire + 1], tx[max_wire];
volatile unsigned used, ready, echo, length, echo_errors, line_errors;
volatile bool invalid, enter;
unsigned state = Recovering, active_cycles, last_tx;
constexpr uint32_t pattern = 0xbadbabe;
void serial() {
  unsigned flags = USART2->ISR;
  if (flags & rx_errors) {
    USART2->ICR = rx_errors;
    invalid = true;
    ++line_errors;
  }
  if (flags & USART_ISR_RXNE_RXFNE) {
    uint8_t b = USART2->RDR;
    if (length) {
      if (echo >= length || tx[echo] != b)
        invalid = true;
      ++echo;
    } else {
      if (used == sizeof rx || ready)
        invalid = true;
      else
        rx[used++] = b;
      TIM3->CNT = 0;
      TIM3->SR = 0;
      TIM3->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
    }
  }
  if (length && flags & USART_ISR_TC) {
    USART2->CR1 &= ~USART_CR1_TCIE;
    DMA1_Channel4->CCR = 0;
    if (invalid || length != echo)
      ++echo_errors;
    else if (enter) {
      release_bus();
      _mail[0] = enter_key;
      _mail[1] = ~enter_key;
      NVIC_SystemReset();
    }
    length = 0;
    invalid = false;
    enter = false;
  }
}
void idle() {
  if (TIM3->SR & TIM_SR_UIF) {
    TIM3->SR = 0;
    if (!length && !ready) {
      if (!invalid && used >= 12 && (rx[0] == 0 || rx[0] == 128) &&
          rx[1] == 0xd5)
        ready = used;
      else
        used = 0;
      invalid = false;
    }
  }
}
unsigned status(unsigned now) {
  const auto *a = imu::get_axes();
  const auto *f = imu::get_fusion();
  unsigned s = state;
  if (a)
    s |= now - a->published_us > 3000 ? AxesStale : AxesValid;
  if (f)
    s |= now - f->published_us > 6000 ? FusionStale : FusionValid;
  if (imu::spi_errors)
    s |= SpiError;
  if (imu::overflows)
    s |= Overflow;
  if (imu::time_errors)
    s |= TimeError;
  if (echo_errors)
    s |= EchoError;
  return s;
}
unsigned response() {
  auto p = pkt.data();
  unsigned now = clock64::now();
  switch (pkt.op()) {
  case Device: {
    const auto &r = *reinterpret_cast<const Record *>(PDB_INFO);
    unsigned data[] = {
        1,
        1,
        _mail[2],
        r.size,
        r.crc,
        0,
        PDB_MARK,
        PDB_APP,
        *reinterpret_cast<const unsigned *>(PDB_APP + PDB_TAG_OFFSET + 8)};
    memcpy(p, data, sizeof data);
    return sizeof data;
  }
  case Config: {
    float data[] = {imu::tick_us(), 8, 1000, 0.244f, 35, 0.061f, 4.375f};
    memcpy(p, data, sizeof data);
    return sizeof data;
  }
  case Health: {
    auto low = &_ebss;
    while (low < &_stack && *low == pattern)
      ++low;
    unsigned data[] = {status(now),
                       imu::spi_errors,
                       imu::overflows,
                       imu::time_errors,
                       echo_errors,
                       line_errors,
                       now,
                       active_cycles,
                       unsigned(&_stack - low) * 4};
    memcpy(p, data, sizeof data);
    return sizeof data;
  }
  case Snapshot: {
    Sample s{imu::tick_us(), now, status(now), {}, {}};
    if (auto a = imu::get_axes())
      s.a = *a;
    if (auto f = imu::get_fusion())
      s.f = *f;
    s.fields<true>(p);
    return snapshot_size;
  }
  case Enter:
    *p = 0;
    return 1;
  default:
    return 0;
  }
}
void process() {
  unsigned n = ready;
  int size = pkt.from_host(rx, n);
  unsigned bytes = size == 0 ? response() : 0;
  unsigned count = bytes ? pkt.encode(tx, reply, bytes) : 0;
  __disable_irq();
  if (count && !invalid &&
      !(USART2->ISR & (USART_ISR_BUSY | USART_ISR_RXNE_RXFNE))) {
    enter = pkt.op() == Enter;
    echo = 0;
    length = count;
    last_tx = TIM2->CNT;
    DMA1->IFCR = DMA_IFCR_CGIF4;
    DMA1_Channel4->CNDTR = count;
    USART2->ICR = USART_ICR_TCCF;
    DMA1_Channel4->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_EN;
    USART2->CR1 |= USART_CR1_TCIE;
  }
  used = ready = 0;
  __enable_irq();
}
} // namespace
void reset() {
  startup();
  for (auto p = &_ebss; uint32_t(p) + 64 < __get_MSP(); ++p)
    *p = pattern;
  IWDG->KR = 0xcccc;
  IWDG->KR = 0x5555;
  IWDG->PR = 3;
  IWDG->RLR = 1500;
  feed();
  clock64_init();
  RCC->AHBENR |= RCC_AHBENR_DMA1EN;
  RCC->APBENR1 |= RCC_APBENR1_TIM2EN;
  TIM2->ARR = ~0u;
  TIM2->CR1 = 1;
  uart(128);
  USART2->CR1 = 0;
  DMAMUX1_Channel3->CCR = 53;
  DMA1_Channel4->CPAR = uint32_t(&USART2->TDR);
  DMA1_Channel4->CMAR = uint32_t(tx);
  USART2->CR3 |= USART_CR3_DMAT;
  // USART2 on this G031 reads RTOEN/RTOR back as zero.
  RCC->APBENR1 |= RCC_APBENR1_TIM3EN;
  TIM3->PSC = 63;
  TIM3->ARR = 63;
  TIM3->EGR = TIM_EGR_UG;
  TIM3->SR = 0;
  TIM3->DIER = TIM_DIER_UIE;
  NVIC_EnableIRQ(TIM3_IRQn);
  USART2->CR1 =
      USART_CR1_TE | USART_CR1_RE | USART_CR1_UE | USART_CR1_RXNEIE_RXFNEIE;
  NVIC_EnableIRQ(USART2_IRQn);
  while (TIM2->CNT < 3200000)
    if (ready)
      process();
  state = imu::init() ? 0u : unsigned(Fault);
  if (state)
    SysTick_Config(640000);
#ifdef TEST_HANG
  fault();
#endif
  uint32_t begin = TIM2->CNT;
  for (;;) {
    if (ready)
      process();
    imu::process();
    if (!length || TIM2->CNT - last_tx < 640000)
      feed();
    __disable_irq();
    if (!imu::pending() && !ready) {
      clock64::update(TIM2->CNT);
      active_cycles += TIM2->CNT - begin;
      __DSB();
      __WFI();
      begin = TIM2->CNT;
    }
    __enable_irq();
  }
}
