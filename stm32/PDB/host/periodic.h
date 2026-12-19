#pragma once
#include "pdb.h"
#include "../e902/shared.h"
#include <pthread.h>
namespace pdb {
// 一个应用线程持有 Hardware 和 Periodic，另一个核或独立线程持有链路。
class Periodic {
    Hardware &hw;
    rt::Mail local{};
    volatile rt::Mail *m;
    int event = -1;
    pthread_t worker{};
    uint32_t read_tick = 0;
    bool started = false;
    static void *loop(void *);

  public:
    explicit Periodic(Hardware &h) : hw(h), m(h.link.mail ? h.link.mail : &local) {}
    ~Periodic() { stop(); }
    Periodic(const Periodic &) = delete;
    Periodic &operator=(const Periodic &) = delete;
    bool start();
    bool stop();
    uint32_t submit(const Cycle &); // 返回投递票号。只对下一拍有效，0 表示未投递
    bool latest();                  // 非阻塞，true 表示有新的周期结果，检查 hw.outcome
    bool wait(int timeout_ms);      // 仅在调用方主动选择等待时使用
    uint32_t tick() const { return rt::get(m->tick); }
    rt::Telemetry timing{};
};
} // namespace pdb
