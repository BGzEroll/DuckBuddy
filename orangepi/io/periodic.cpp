#include "periodic.h"
#include <sys/eventfd.h>
#include <unistd.h>
#include <poll.h>
#include <ctime>
#include <cerrno>
#include <cstring>

namespace pdb {
using rt::get;
using rt::put;
using rt::u32;
static int64_t now(clockid_t id = CLOCK_MONOTONIC) {
    timespec t;
    clock_gettime(id, &t);
    return t.tv_sec * 1000000000LL + t.tv_nsec;
}
static u32 counter(int64_t ns) { return u32(uint64_t(ns) * 26 / 1000); }
bool Periodic::start() {
    if (!hw.count || hw.periodic || hw.result == 255) return false;
    alignas(4) uint8_t data[128]{};
    Cycle read;
    auto n = hw.prepare(read, data);
    if (!n) return false;
    rt::copy_out(m->base, data, n);
    m->base_size = n;
    put(m->submitted, 0);
    read_tick = get(m->published);
    put(m->status, 0);
    if (hw.link.mail) {
        event = hw.link.event;
        if (!hw.link.signal(hw.link.context, rt::start)) {
            hw.result = 255;
            return false;
        }
    } else {
        event = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
        if (event < 0) return false;
        put(m->running, rt::active);
        if (pthread_create(&worker, nullptr, loop, this)) {
            close(event);
            return false;
        }
    }
    hw.periodic = started = true;
    return true;
}
bool Periodic::stop() {
    if (!started) return true;
    bool ok = true;
    if (hw.link.mail)
        ok = hw.link.signal(hw.link.context, rt::stop);
    else {
        put(m->running, rt::idle);
        pthread_join(worker, nullptr);
        close(event);
    }
    hw.periodic = started = false;
    if (!ok || get(m->status) == 255) hw.result = 255;
    return hw.result != 255;
}
uint32_t Periodic::submit(const Cycle &c) {
    if (!started || get(m->running) != rt::active) return 0;
    alignas(4) uint8_t data[128], frame[max_request]{};
    unsigned n = hw.prepare(c, data);
    if (!n) return 0;
    auto ns = now();
    u32 ticket = get(m->submitted) + 1;
    if (!ticket) ticket = 1;
    u32 target = get(m->tick) + 1;
    unsigned size = encode(frame, Exchange, target, data, n);
    auto &slot = m->cmd[ticket & 1];
    put(slot.ticket, 0);
    put(slot.for_tick, target);
    put(slot.size, size);
    put(slot.submitted_lo, u32(ns));
    put(slot.submitted_hi, u32(ns >> 32));
    rt::copy_out(reinterpret_cast<volatile u32 *>(slot.frame), frame, size);
    put(slot.ticket, ticket);
    put(m->submitted, ticket);
    return ticket;
}
bool Periodic::latest() {
    if (!started) return false;
    u32 id = get(m->published);
    if (id == read_tick) return false;
    auto &slot = m->result[id & 1];
    rt::Telemetry t;
    rt::copy_in(reinterpret_cast<uint8_t *>(&t), reinterpret_cast<const volatile u32 *>(&slot.info),
                sizeof t);
    if (t.tick != id || t.size > 512) return false;
    rt::copy_in(hw.rx, reinterpret_cast<const volatile u32 *>(slot.data), t.size);
    rt::barrier();
    if (get(m->published) != id) return false;
    read_tick = id;
    timing = t;
    hw.seq = uint16_t(id);
    hw.result = t.size ? hw.rx[reply::status] : 255;
    hw.device_error = t.size ? hw.rx[reply::error] : 0;
    hw.outcome = {hw.seq, written_mask(hw.rx, t.size), hw.result,
                  hw.device_error, t.size != 0};
    if (!hw.result && !hw.publish(hw.rx, t.size)) hw.result = hw.outcome.result = result::frame;
    return true;
}
bool Periodic::wait(int timeout_ms) {
    const auto limit = now() + timeout_ms * 1000000LL;
    while (started) {
        if (latest()) return true;
        auto left = limit - now();
        pollfd p{event, POLLIN, 0};
        if (left <= 0 || poll(&p, 1, (left + 999999) / 1000000) != 1) return false;
        uint64_t value;
        if (read(event, &value, hw.link.mail ? 4 : 8) < 0) return false;
    }
    return false;
}
void *Periodic::loop(void *arg) {
    auto &io = *static_cast<Periodic *>(arg);
    auto &m = *io.m;
    const auto link = io.hw.link;
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(7, &set);
    pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    sched_param param{20};
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    alignas(4) uint8_t tx[max_request]{}, rx[max_frame + 2]{};
    auto due = now() + 10000000;
    for (;;) {
        timespec ts{due / 1000000000, due % 1000000000};
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
        }
        if (get(m.running) != rt::active) break;
        auto cpu = now(CLOCK_THREAD_CPUTIME_ID);
        rt::Telemetry t{};
        // 服务线程迟到时丢弃完整错过的时隙，不追发它们的目标。
        unsigned lost = (now() - due) / 10000000;
        due += int64_t(lost) * 10000000;
        put(m.skipped, get(m.skipped) + lost);
        t.scheduled = counter(due);
        t.tick = get(m.tick) + 1 + lost;
        put(m.tick, t.tick);
        t.wire_size = rt::prepare(m, t.tick, tx, t);
        t.started = counter(now());
        t.size = link.transfer(link.context, tx, t.wire_size, Exchange, t.tick, rx);
        t.finished = counter(now());
        t.busy = now(CLOCK_THREAD_CPUTIME_ID) - cpu;
        if (t.size > 512) t.size = 0;
        if (!t.size || rx[reply::status]) {
            put(m.status, t.size ? rx[reply::status] : 255);
            put(m.running, rt::error);
        }
        rt::publish(m, t, rx);
        uint64_t notify = 1;
        auto notified = write(io.event, &notify, sizeof notify);
        (void)notified;
        if (get(m.running) != rt::active) break;
        due += 10000000;
        if (now() >= due) {
            auto missed = 1 + (now() - due) / 10000000;
            put(m.skipped, get(m.skipped) + missed);
            put(m.tick, get(m.tick) + missed);
            due += missed * 10000000;
        }
    }
    return nullptr;
}
} // namespace pdb
