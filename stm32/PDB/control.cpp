#include "control.h"
#include "bus.h"
#include <string.h>

namespace control {
namespace {
enum class State { off, acquire, hold, engage, on, release };
enum class Op { idle, read, hold, engage, write, release };
State state;
Op op;
uint8_t list[servo::max_count];
unsigned size, write_rate;
servo::Goal targets[servo::max_count];
bool read_due, write_due, dirty, prefer_write;
Counters stats;
} // namespace

const Counters &counters() { return stats; }
bool init(const uint8_t *ids, unsigned count, unsigned read_hz, unsigned write_hz) {
    if (!count || count > servo::max_count || state != State::off || servo::busy()) return false;
    for (unsigned i = 0; i < count; i++) {
        if (ids[i] >= servo::broadcast) return false;
        for (unsigned j = 0; j < i; j++)
            if (ids[j] == ids[i]) return false;
    }
    memcpy(list, ids, count);
    size = count;
    write_rate = write_hz;
    stats = {};
    read_due = write_due = dirty = prefer_write = false;
    bus::periodic(read_hz);
    return true;
}

// 独立只读应用没有命令源，保留这三个正式控制入口，避免 LTO 移除主动控制路径。
#define CONTROL_API __attribute__((used, section(".control_api")))
CONTROL_API bool enable(uint16_t current, uint16_t speed) {
    if (!size || state != State::off || !current || current > 2047 || !speed || speed > 32767 ||
        !write_rate)
        return false;
    for (unsigned i = 0; i < size; i++) targets[i] = {0, current, speed};
    bus::notified = true;
    state = State::acquire;
    read_due = true;
    return true;
}
bool enabled() { return state == State::on; }
CONTROL_API bool set_targets(const servo::Goal *goals) {
    if (!enabled()) return false;
    // 只有正在发送的目标帧不能直接改写。
    dirty = op == Op::write;
    if (dirty) memcpy(targets, goals, size * sizeof(*goals));
    else return servo::prepare_write(list, goals, size);
    return true;
}
CONTROL_API void disable() {
    bus::write_periodic(0);
    dirty = write_due = false;
    bus::notified = true;
    state = State::release;
}

Event process() {
    bus::notified = false;
    if (!servo::pending()) return Event::none;
    servo::process();
    if (servo::busy()) {
        if (servo::pending()) bus::notified = true;
        return Event::none;
    }
    const Op done = op;
    op = Op::idle;
    if (servo::reply().result != servo::Result::ok) {
        ++stats.errors;
        if (done == Op::release || state == State::acquire)
            state = State::off;
        else if (state != State::off)
            disable();
        return Event::error;
    }
    if (state == State::release && done != Op::release) return Event::none;
    switch (done) {
    case Op::read:
        ++stats.reads;
        prefer_write = true;
        if (state == State::acquire) {
            for (unsigned i = 0; i < size; i++) {
                const auto &s = servo::sample(i);
                if (s.status || s.position_raw < 0 || s.position_raw > 4095) {
                    state = State::off;
                    ++stats.errors;
                    return Event::error;
                }
                targets[i].position = s.position_raw;
            }
            state = State::hold;
            dirty = true;
        }
        return Event::feedback;
    case Op::hold:
        state = State::engage;
        break;
    case Op::engage:
        state = State::on;
        bus::write_periodic(write_rate);
        return Event::enabled;
    case Op::write:
        ++stats.writes;
        prefer_write = false;
        return Event::written;
    case Op::release:
        state = State::off;
        return Event::disabled;
    default:
        break;
    }
    return Event::none;
}

void dispatch() {
    if (bus::take_tick()) {
        if (read_due) ++stats.missed_reads;
        read_due = true;
    }
    if (bus::take_write()) {
        if (write_due)
            ++stats.missed_writes;
        else
            prefer_write = false;
        write_due = true;
    }
    // 读应答期间即可准备下一帧，绝不改写正在发送或待校验的 DMA 源。
    if (dirty && (op == Op::idle || op == Op::read)) dirty = !servo::prepare_write(list, targets, size);
    if (op != Op::idle) return;
    if (state == State::release) {
        servo::sync_torque(list, size, false);
        op = Op::release;
    } else if (state == State::hold) {
        servo::send_prepared();
        op = Op::hold;
    } else if (state == State::engage) {
        servo::sync_torque(list, size, true);
        op = Op::engage;
    } else if (write_due && enabled() && (!read_due || prefer_write)) {
        write_due = false;
        servo::send_prepared();
        op = Op::write;
    } else if (read_due) {
        read_due = false;
        servo::sync_read(list, size);
        op = Op::read;
    }
}
bool pending() { return bus::notified; }
} // namespace control
