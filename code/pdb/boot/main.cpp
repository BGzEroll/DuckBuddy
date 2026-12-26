#include "../common/common.h"
#include "update.h"
using namespace direct;

namespace {
volatile bool ecc;
void nmi() {
  if (FLASH->ECCR & FLASH_ECCR_ECCD) {
    ecc = true;
    FLASH->ECCR |= FLASH_ECCR_ECCD;
  } else
    NVIC_SystemReset();
}
void fault() {
  release_bus();
  NVIC_SystemReset();
}
__attribute__((section(".vectors"), used)) const Handler vectors[] = {
    reinterpret_cast<Handler>(&_stack), reset, nmi, fault};
struct Flash {
  uint32_t checksum(const void *data, unsigned n) {
    CRC->CR = CRC_CR_RESET | CRC_CR_REV_IN_0 | CRC_CR_REV_OUT;
    auto p = static_cast<const uint8_t *>(data);
    while (n--)
      *reinterpret_cast<volatile uint8_t *>(&CRC->DR) = *p++;
    return ~CRC->DR;
  }
  const uint8_t *app() { return reinterpret_cast<const uint8_t *>(PDB_APP); }
  const Record &record() { return *reinterpret_cast<const Record *>(PDB_INFO); }
  bool error() { return ecc; }
  static constexpr unsigned errors =
      FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
      FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR |
      FLASH_SR_RDERR;
  bool wait() {
    while (FLASH->SR & (FLASH_SR_BSY1 | FLASH_SR_CFGBSY)) {
    }
    FLASH->CR = 0;
    return !(FLASH->SR & errors);
  }
  bool erase(unsigned addr) {
    feed();
    if (addr == PDB_INFO) {
      ecc = false;
      if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = 0x45670123;
        FLASH->KEYR = 0xcdef89ab;
      }
      FLASH->SR = errors | FLASH_SR_EOP;
    }
    FLASH->CR =
        FLASH_CR_PER | (((addr - PDB_FLASH) / PDB_PAGE) << FLASH_CR_PNB_Pos);
    FLASH->CR |= FLASH_CR_STRT;
    if (!wait())
      return false;
    for (unsigned i = 0; i < PDB_PAGE; i += 4)
      if (*reinterpret_cast<volatile uint32_t *>(addr + i) != ~0u)
        return false;
    return !ecc;
  }
  bool program(unsigned addr, const uint8_t *p, unsigned len) {
    for (unsigned i = 0; i < len; i += 8) {
      auto q = reinterpret_cast<volatile uint32_t *>(addr + i);
      uint32_t lo = word(p + i), hi = word(p + i + 4);
      FLASH->CR = FLASH_CR_PG;
      q[0] = lo;
      __ISB();
      q[1] = hi;
      if (!wait() || q[0] != lo || q[1] != hi || ecc)
        return false;
    }
    return true;
  }
};
Update<Flash> image;
Packet pkt;
uint8_t wire[max_wire + 1];
bool send(unsigned len) {
  unsigned n = pkt.encode(wire, reply, len);
  for (unsigned i = 0; i < n; ++i) {
    USART2->TDR = wire[i];
    unsigned start = TIM2->CNT;
    while (!(USART2->ISR & USART_ISR_RXNE_RXFNE))
      if (TIM2->CNT - start > 1600)
        return false;
    if (USART2->RDR != wire[i] || (USART2->ISR & rx_errors))
      return false;
  }
  while (!(USART2->ISR & USART_ISR_TC)) {
  }
  return true;
}
} // namespace
void reset() {
  startup();
  uint32_t reason = RCC->CSR;
  RCC->CSR |= RCC_CSR_RMVF;
  bool enter = (reason & RCC_CSR_SFTRSTF) && _mail[0] == enter_key &&
               _mail[1] == ~enter_key;
  _mail[0] = _mail[1] = 0;
  _mail[2] = reason;
  RCC->AHBENR |= RCC_AHBENR_CRCEN;
  bool valid = image.valid();
  bool launch = valid && !enter && !(reason & RCC_CSR_IWDGRSTF);
  RCC->APBENR1 |= RCC_APBENR1_TIM2EN;
  TIM2->ARR = ~0u;
  TIM2->CR1 = 1;
  uart(32);
  unsigned used = 0, last = TIM2->CNT;
  bool bad = true;
  unsigned armed = 65536;
  for (;;) {
    feed();
    if (launch && TIM2->CNT >= 1920000 && !used) {
      release_bus();
      RCC->APBRSTR1 = RCC_APBRSTR1_TIM2RST | RCC_APBRSTR1_USART2RST;
      RCC->APBRSTR1 = 0;
      RCC->APBENR1 &= ~(RCC_APBENR1_TIM2EN | RCC_APBENR1_USART2EN);
      RCC->AHBENR &= ~RCC_AHBENR_CRCEN;
      SCB->VTOR = PDB_APP;
      __DSB();
      __ISB();
      asm volatile("msr msp,%0\n bx %1" ::"r"(word(image.mem.app())),
                   "r"(word(image.mem.app() + 4))
                   : "memory");
      __builtin_unreachable();
    }
    unsigned s = USART2->ISR;
    if (s & rx_errors) {
      bad = true;
      USART2->ICR = rx_errors;
    }
    if (s & USART_ISR_RXNE_RXFNE) {
      uint8_t b = USART2->RDR;
      if (used < sizeof wire)
        wire[used++] = b;
      else
        bad = true;
      last = TIM2->CNT;
      continue;
    }
    if ((!used && !bad) || TIM2->CNT - last < 1024)
      continue;
    int n = bad ? -1 : pkt.from_host(wire, used);
    bad = false;
    used = 0;
    if (n < 0 || !command(pkt.op(), n)) {
      armed = 65536;
      continue;
    }
    bool ok = false, reboot = false;
    auto p = pkt.data();
    unsigned len = 1, expect = armed;
    armed = 65536;
    switch (pkt.op()) {
    case Device:
    case Info: {
      auto &r = image.mem.record();
      uint32_t info[] = {0,
                         valid,
                         reason,
                         valid ? r.size : image.size,
                         valid ? r.crc : image.crc,
                         image.done,
                         PDB_MARK,
                         PDB_APP,
                         0};
      memcpy(p, info, len = sizeof info);
      if (pkt.op() == Info) {
        launch = false;
        armed = uint16_t(pkt.seq() + 1);
      }
      break;
    }
    case Begin:
      if (pkt.seq() == expect) {
        ok = image.begin(p);
        valid = image.valid();
      }
      break;
    case Write:
      ok = image.write(p);
      break;
    case Finish:
      reboot = ok = valid = image.finish();
      break;
    case Run:
      reboot = ok = valid = image.valid();
      break;
    default:
      continue;
    }
    if (len == 1)
      *p = !ok;
    if (!send(len)) {
      release_bus();
      for (;;) {
      }
    }
    if (reboot) {
      release_bus();
      NVIC_SystemReset();
    }
  }
}
