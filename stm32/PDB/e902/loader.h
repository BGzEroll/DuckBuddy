#pragma once
#include "shared.h"
#include "../host/pdb.h"
namespace rt {
// 内核独占 UART7，文件生命周期控制短时 E902 实验。
class Loader {
    int fd = -1;
    volatile Mail *mail = nullptr;
    static unsigned transfer(void *, const uint8_t *, unsigned, pdb::Command, uint16_t, uint8_t *);
    static bool signal(void *, u32);

  public:
    Loader() = default;
    Loader(const Loader &) = delete;
    Loader &operator=(const Loader &) = delete;
    bool begin();
    ~Loader();
    pdb::Link link() { return {this, transfer, mail, fd, signal}; }
    const volatile Mail &stats() const { return *mail; }
    bool ping() { return signal(this, rt::ping); }
};
} // namespace rt
