#pragma once
#include "shared.h"
#include <signal.h>
#include "../host/pdb.h"
namespace rt {
// 单次台架接管。析构时先停核再恢复原厂向量和串口。
class Loader {
    volatile Mail *mail = nullptr;
    int serial = -1;
    sigset_t oldmask{};
    volatile uint32_t *ram, *cfg, *reset, *uart, *clk;
    uint32_t vector, control, ier, apbs;
    static unsigned transfer(void *, const uint8_t *, unsigned, pdb::Command, uint16_t, uint8_t *);

  public:
    Loader() = default;
    Loader(const Loader &) = delete;
    Loader &operator=(const Loader &) = delete;
    bool begin(const char *path);
    ~Loader();
    pdb::Link link() { return {this, transfer}; }
    bool schedule = false;
    const volatile Mail &stats() const { return *mail; }
};
} // namespace rt
