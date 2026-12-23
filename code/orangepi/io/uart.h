#pragma once
#include "pdb.h"
namespace pdb {
class Uart {
    int fd = -1;
    uint8_t input[4096];
    static unsigned transfer(void *, const uint8_t *, unsigned, Command, uint16_t, uint8_t *);

  public:
    // Only a driver rejection before DMA submission proves a request was not sent.
    bool rejected = false;
    bool open_port(const char *name = "/dev/pdb-uart7");
    bool counters(uint64_t (&data)[4]) const;
    Link link() { return {this, transfer}; }
    Uart() = default;
    Uart(const Uart &) = delete;
    Uart &operator=(const Uart &) = delete;
    ~Uart();
};
} // namespace pdb
