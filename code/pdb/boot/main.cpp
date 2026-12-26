#include "uart.h"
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
__attribute__((section(".vectors"), used)) const handler vectors[] = {
    reinterpret_cast<handler>(&_stack), reset, nmi, fault};
struct flash {
  uint32_t checksum(const void *data, unsigned n) {
    CRC->CR = CRC_CR_RESET | CRC_CR_REV_IN_0 | CRC_CR_REV_OUT;
    auto p = static_cast<const uint8_t *>(data);
    while (n--)
      *reinterpret_cast<volatile uint8_t *>(&CRC->DR) = *p++;
    return ~CRC->DR;
  }
  const uint8_t *app() { return reinterpret_cast<const uint8_t *>(PDB_APP); }
  const app_info &record() {
    return *reinterpret_cast<const app_info *>(PDB_INFO);
  }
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
update_state<flash> image;
packet pkt;
uint8_t wire[max_wire + 1];
} // namespace
void reset() {
  startup();
  uint32_t reason = RCC->CSR;
  RCC->CSR |= RCC_CSR_RMVF;
  bool enter = take_boot_request(reason);
  RCC->AHBENR |= RCC_AHBENR_CRCEN;
  bool valid = image.valid();
  bool launch = valid && !enter && !(reason & RCC_CSR_IWDGRSTF);
  RCC->APBENR1 |= RCC_APBENR1_TIM2EN;
  TIM2->ARR = ~0u;
  TIM2->CR1 = 1;
  init_uart(32);
  USART2->CR1 = uart_enable;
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
    if (n < 0 || !pdb_command(pkt.op(), n)) {
      armed = 65536;
      continue;
    }
    bool ok = false, reboot = false;
    auto p = pkt.data();
    unsigned len = 1, expect = armed;
    armed = 65536;
    switch (pkt.op()) {
    case pdb_device:
    case pdb_info: {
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
      len = sizeof info;
      memcpy(p, info, len);
      if (pkt.op() == pdb_info) {
        launch = false;
        armed = uint16_t(pkt.seq() + 1);
      }
      break;
    }
    case pdb_begin:
      if (pkt.seq() == expect) {
        ok = image.begin(p);
        valid = image.valid();
      }
      break;
    case pdb_write:
      ok = image.write(p);
      break;
    case pdb_finish:
      valid = image.finish();
      reboot = ok = valid;
      break;
    case pdb_run:
      valid = image.valid();
      reboot = ok = valid;
      break;
    default:
      continue;
    }
    if (len == 1)
      *p = !ok;
    send_reply(wire, pkt.encode(wire, reply, len));
    if (reboot) {
      release_bus();
      NVIC_SystemReset();
    }
  }
}
