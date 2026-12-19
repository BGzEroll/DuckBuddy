#pragma once
#include "pdb.h"
namespace pdb {
class Uart {
    int fd = -1;
    unsigned tail = 0;
    uint8_t input[4096];
    static unsigned transfer(void *, const uint8_t *, unsigned, Command, uint16_t, uint8_t *);

  public:
    bool open_port(const char *name = "/dev/ttyS7");
    Link link() { return {this, transfer}; }
    Uart() = default;
    Uart(const Uart &) = delete;
    Uart &operator=(const Uart &) = delete;
    ~Uart();
};
} // namespace pdb
