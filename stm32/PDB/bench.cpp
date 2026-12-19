// 仅 MODE=profile BENCH=1，SWD 写入命令。上电不发包。
#include "servo.h"
#include "bus.h"
#include "timebase.h"
#include <string.h>
#include <stddef.h>

namespace {
struct Meter {
    uint32_t sum, peak;
    void add(uint32_t n) {
        sum += n;
        if (n > peak) peak = n;
    }
};
struct Capture {
    uint32_t us;
    int16_t pos, speed, load, current;
};
struct Bench {
    volatile uint32_t command;
    uint32_t id, address, length, hz, count, stride;
    uint32_t done, result, error, ok, fail, missed, changed, position_changed;
    uint32_t first, last, start, total, frames;
    Meter transaction, wire, tail, response, handling;
    int32_t min_pos, max_pos, min_speed, max_speed, min_load, max_load, min_current, max_current;
    uint32_t echo, line, timeout;
    bus::Metrics irq;
    servo::Profile profiling;
    servo::Feedback last_sample;
    uint8_t data[80];
    union {
        Capture trace[120];
        uint32_t changes[360];
    };
};
static_assert(offsetof(Bench, trace) == 352 && sizeof(Bench) == 1792);
__attribute__((used)) Bench test;
uint32_t job;
bool waiting;
uint8_t id;
servo::Feedback previous;

void finish() {
    bus::periodic(0);
    test.total = TIM2->CNT - test.start;
    if (job == 1 || job == 3 || job == 4 || job == 8) {
        memcpy(test.data, &bus::de_high, 4);
        memcpy(test.data + 4, &bus::de_low, 4);
    }
    test.irq = bus::metrics;
    test.profiling = servo::profile;
    job = 0;
    __DMB();
    test.done = 1;
}
void record() {
    auto &s = servo::sample();
    if (!test.frames) {
        test.min_pos = test.max_pos = s.position_raw;
        test.min_speed = test.max_speed = s.speed_raw;
        test.min_load = test.max_load = s.load;
        test.min_current = test.max_current = s.current_raw;
    } else {
        if (previous.position_raw != s.position_raw) ++test.position_changed;
        if (previous.position_raw != s.position_raw || previous.speed_raw != s.speed_raw ||
            previous.load != s.load || previous.current_raw != s.current_raw) {
            if (job == 8 && test.changed < 360) test.changes[test.changed] = s.received_us;
            ++test.changed;
        }
    }
    auto bounds = [](int v, int32_t &lo, int32_t &hi) {
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    };
    bounds(s.position_raw, test.min_pos, test.max_pos);
    bounds(s.speed_raw, test.min_speed, test.max_speed);
    bounds(s.load, test.min_load, test.max_load);
    bounds(s.current_raw, test.min_current, test.max_current);
    if (job == 7 && s.speed_raw != 0 && s.current_raw != 0 && s.load != 0) {
        unsigned pos = s.speed_raw < 0 ? 65 : 50;
        if (!test.data[pos])
            for (int i = 0; i < 15; ++i) test.data[pos + i] = bus::rx[13 + i];
    }
    if (job != 8 && test.stride && test.frames % test.stride == 0 && test.frames / test.stride < 120)
        test.trace[test.frames / test.stride] = {s.received_us, s.position_raw, s.speed_raw, s.load,
                                                 s.current_raw};
    previous = s;
    test.last_sample = s;
    test.frames++;
}
// 一次性空载实验，仅由 SWD 命令 7 触发，位置从本次实读值开始。
enum class Phase { setup, hold, check, enable, confirm, move, goal, inspect, off, verify };
Phase phase;
int home;
unsigned cycle;

void motion_start() {
    phase = Phase::setup;
    waiting = true;
    servo::read(id, 0, 71);
}

void stop_motion() {
    bus::periodic(0);
    phase = Phase::off;
    waiting = true;
    servo::torque(id, false);
}

void motion() {
    using namespace servo;
    bool due = bus::take_tick();
    if (waiting && busy()) return;
    if (!waiting) {
        if (due) {
            phase = Phase::move;
            waiting = feedback(id);
        }
        return;
    }
    const auto &r = reply();
    if (r.result != Result::ok) {
        test.fail++;
        test.error = r.error;
        test.result = unsigned(r.result);
        if (phase == Phase::off || phase == Phase::verify || phase == Phase::setup)
            finish();
        else
            stop_motion();
        return;
    }
    ++test.ok;
    const auto *d = r.data;
    switch (phase) {
    case Phase::setup:
        home = d[56] | (d[57] << 8);
        if (d[3] != 10 || d[4] != 31 || d[33] || d[40] || d[55] != 1 || d[65] || d[62] < 60 ||
            d[62] > 84 || home < 55 || home > 4040 || d[9] || d[10] || d[11] != 255 || d[12] != 15) {
            test.error = 255;
            finish();
            return;
        }
        test.data[0] = home;
        test.data[1] = home >> 8;
        phase = Phase::hold;
        set_goal(id, {uint16_t(home), 240, 4});
        break;
    case Phase::hold:
        phase = Phase::check;
        read(id, 40, 8);
        break;
    case Phase::check:
        memcpy(test.data + 2, d, 8);
        if ((d[2] | (d[3] << 8)) != home) {
            test.error = 254;
            stop_motion();
            break;
        }
        phase = Phase::enable;
        torque(id, true);
        break;
    case Phase::enable:
        phase = Phase::confirm;
        read(id, 40, 8);
        break;
    case Phase::confirm:
        memcpy(test.data + 10, d, 8);
        if (d[0] != 1) {
            test.error = 253;
            stop_motion();
            break;
        }
        bus::periodic(1000);
        cycle = 0;
        waiting = false;
        break;
    case Phase::move: {
        record();
        auto s = sample();
        if (s.status || s.position_raw < home - 55 || s.position_raw > home + 55 ||
            s.current_raw > 600 || s.current_raw < -600) {
            test.error = 252;
            stop_motion();
            break;
        }
        if (++cycle >= 1200) {
            stop_motion();
            break;
        }
        if (cycle % 10) {
            waiting = false;
            break;
        }
        // 每 10 ms 走 2 counts，幅度 ±36 counts，含低速双向及回到起点。
        int j = cycle / 10;
        int delta = j < 18   ? 2 * j
                    : j < 30 ? 36
                    : j < 66 ? 36 - 2 * (j - 30)
                    : j < 78 ? -36
                    : j < 96 ? -36 + 2 * (j - 78)
                             : 0;
        Goal g = {uint16_t(home + delta), uint16_t(j < 30 ? 240 : 260), uint16_t(j < 30 ? 4 : 5)};
        phase = Phase::goal;
        sync_write(&id, &g, 1);
        break;
    }
    case Phase::goal:
        if (cycle == 240 || cycle == 710 || cycle == 1100) {
            phase = Phase::inspect;
            read(id, 40, 8);
        } else
            waiting = false;
        break;
    case Phase::inspect:
        memcpy(test.data + (cycle == 240 ? 18 : cycle == 710 ? 26 : 34), d, 8);
        waiting = false;
        break;
    case Phase::off:
        phase = Phase::verify;
        read(id, 40, 8);
        break;
    case Phase::verify:
        memcpy(test.data + 42, d, 8);
        if (!test.fail && !test.error && !d[0]) test.result = unsigned(Result::ok);
        finish();
        break;
    }
}

void submit() {
    using namespace servo;
    switch (job) {
    case 1:
        ping(id);
        break;
    case 2:
        if (test.length > sizeof test.data || !read(id, test.address, test.length)) {
            finish();
            return;
        }
        break;
    case 8:
    case 3:
        feedback(id);
        break;
    case 10:
        if (!set_id(id, test.address)) {
            finish();
            return;
        }
        break;
    case 9:
        probe(test.address);
        break;
    case 4:
        sync_read(&id, 1);
        break;
    case 5:
        set_mode(id, 0);
        break;
    case 6:
        torque(id, false);
        break;
    default:
        finish();
        return;
    }
    waiting = true;
}
} // namespace

void bench_process() {
    if (!job) {
        if (!test.command) return;
        job = test.command;
        test.command = 0;
        id = test.id;
        memset(&test.done, 0, offsetof(Bench, trace) - offsetof(Bench, done));
        bus::metrics = {};
        bus::de_high = bus::de_low = 0;
        servo::profile = {};
        test.start = TIM2->CNT;
        if (id >= servo::broadcast) {
            test.error = 255;
            finish();
            return;
        }
        if (job == 7) {
            motion_start();
            return;
        }
        if (test.hz) bus::periodic(test.hz);
        submit();
        return;
    }
    if (job == 7) {
        motion();
        return;
    }
    if (waiting && !servo::busy()) {
        waiting = false;
        const auto &r = servo::reply();
        const auto &m = bus::metrics;
        test.result = unsigned(r.result);
        test.error = r.error;
        if (r.result == servo::Result::ok) {
            if (!test.ok) test.first = m.start;
            test.last = m.end;
            test.ok++;
            test.transaction.add(m.end - m.start);
            test.wire.add(m.tx_end - m.start);
            test.tail.add(m.tx_end - m.dma_end);
            test.response.add(m.end - m.tx_end);
            test.handling.add(servo::profile.published - m.start);
            if (job == 9) test.data[0] = r.id;
            if (job == 2) memcpy(test.data, r.data, r.length);
            if (job == 3 || job == 4 || job == 8) record();
        } else {
            test.fail++;
            if (r.result == servo::Result::timeout) test.timeout++;
            if (r.result == servo::Result::echo) test.echo++;
            if (r.result == servo::Result::line) test.line++;
        }
        if (test.ok + test.fail >= test.count) {
            finish();
            return;
        }
        if (!test.hz) submit();
    }
    if (bus::take_tick()) {
        if (waiting)
            test.missed++;
        else
            submit();
    }
}
