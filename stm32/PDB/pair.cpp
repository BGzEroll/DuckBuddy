// 仅 Profile BENCH=2。SWD 触发，复用正式收发和调度器。
#include "control.h"
#include "bus.h"
#include "timebase.h"
#include <string.h>
#include <stddef.h>

namespace servo {
extern unsigned policy;
}

namespace {
constexpr uint8_t ids[] = {100, 99};
struct Measure {
    uint32_t sum, peak;
    void add(uint32_t dt) {
        sum += dt;
        if (dt > peak) peak = dt;
    }
};
struct Point {
    uint32_t us;
    int16_t a, b, goal_a, goal_b;
};
struct Log {
    volatile uint32_t command;
    uint32_t hz, write_hz, ms, policy;
    uint32_t done, errors, reads, writes, miss_r, miss_w, start, elapsed;
    Measure duration, foreground, spacing, lead, write_time, follow, period_error;
    uint32_t follow_count, prev_start, rx_early, total_wait, gaps, points;
    bus::Metrics irq;
    bus::RxMetrics rx;
    servo::Profile parse;
    servo::StreamMetrics stream;
    uint32_t stop_flags;
    union {
        Point path[80];
        uint16_t distribution[160][3];
    };
};
__attribute__((used)) Log run;
uint32_t job;
enum class Phase { check1, check2, arming, active, stopping, retry_off, off1, off2 };
Phase phase;
int home[2];
servo::Goal targets[2];
unsigned last_point;
bool last_read;
uint32_t previous_end;
using control::Event;

void reset_meters() {
    servo::profile = {};
    servo::streaming = {};
    bus::metrics = {};
    bus::rx_metrics = {};
    run.start = TIM2->CNT;
    last_point = 0;
    last_read = false;
    previous_end = 0;
}

void snapshot() {
    run.elapsed = TIM2->CNT - run.start;
    run.irq = bus::metrics;
    run.rx = bus::rx_metrics;
    run.parse = servo::profile;
    run.stream = servo::streaming;
    if (job >= 4) {
        run.miss_r = control::counters().missed_reads;
        run.miss_w = control::counters().missed_writes;
    }
    bus::periodic(0);
    bus::write_periodic(0);
}
void finish() {
    if (job != 5 || phase != Phase::off2) snapshot();
    job = 0;
    __DMB();
    run.done = 1;
}

void measure(bool read) {
    auto &m = bus::metrics;
    if (previous_end) {
        run.total_wait += m.start - previous_end;
        run.gaps++;
        if (last_read && !read) {
            run.follow.add(m.start - previous_end);
            run.follow_count++;
        }
    }
    last_read = read;
    previous_end = m.end;
    if (!read) {
        run.write_time.add(m.end - m.start);
        run.writes++;
        return;
    }
    if (run.reads && run.hz) {
        int error = int(m.start - run.prev_start) - int(1000000 / run.hz) * 64;
        run.period_error.add(error < 0 ? -error : error);
    }
    run.prev_start = m.start;
    run.duration.add(m.end - m.start);
    run.foreground.add(servo::profile.published - m.start);
    run.lead.add(bus::stamps[0] - m.tx_end);
    const auto &g = *servo::group();
    unsigned gap = g.count > 1 ? bus::stamps[1] - bus::stamps[0] : 0;
    run.spacing.add(gap);
    if (g.count > 1 && int32_t(m.end - servo::streaming.first_done) > 0) run.rx_early++;
    if (job != 5 && run.reads < 160) {
        auto &p = run.distribution[run.reads];
        p[0] = m.end - m.start;
        p[1] = servo::profile.published - m.start;
        p[2] = gap;
    }
    run.reads++;
}

bool expired() { return TIM2->CNT - run.start >= run.ms * 64000; }
void fast_read() {
    if (job == 1)
        servo::feedback(ids[0]);
    else
        servo::sync_read(ids, job == 2 ? 1 : 2);
}

bool valid(const uint8_t *d, unsigned i) {
    home[i] = d[56] | (d[57] << 8);
    return d[3] == 10 && d[4] == 31 && d[5] == ids[i] && !d[6] && !d[33] && !d[40] && d[55] == 1 &&
           !d[65] && d[62] >= 60 && d[62] <= 84 && !d[9] && !d[10] && d[11] == 255 && d[12] == 15 &&
           home[i] >= 2 && home[i] <= 4093;
}

void start() {
    job = run.command;
    run.command = 0;
    memset(&run.done, 0, offsetof(Log, path) - offsetof(Log, done));
    servo::policy = run.policy;
    reset_meters();
    if (job < 1 || job > 5) {
        run.errors++;
        finish();
        return;
    }
    if (job <= 3)
        fast_read();
    else if (job == 4) {
        control::init(ids, 2, run.hz, 0);
        phase = Phase::active;
    } else {
        phase = Phase::check1;
        servo::read(ids[0], 0, 71);
    }
}

void setup_or_verify() {
    if (!servo::pending()) return;
    servo::process();
    if (servo::busy()) return;
    const auto &r = servo::reply();
    bool ok = r.result == servo::Result::ok;
    if (phase == Phase::off1 || phase == Phase::off2) {
        if (!ok || r.data[0])
            ++run.errors;
        else
            run.stop_flags |= phase == Phase::off1 ? 1u : 2u;
        if (phase == Phase::off1) {
            phase = Phase::off2;
            servo::read(ids[1], 40, 1);
        } else
            finish();
        return;
    }
    unsigned i = phase == Phase::check2;
    if (!ok || !valid(r.data, i)) {
        run.errors++;
        finish();
        return;
    }
    if (!i) {
        phase = Phase::check2;
        servo::read(ids[1], 0, 71);
    } else {
        control::init(ids, 2, run.hz, run.write_hz);
        phase = Phase::arming;
        control::enable(280, 7);
    }
}

void trajectory() {
    // 先单独动第一只，再同向、反向、回原位，各段 500 ms。向行程余量大的一侧展开。
    constexpr int16_t waypoints[][2] = {{0, 0}, {65, 0}, {120, 50}, {60, 105}, {0, 0}};
    unsigned t = (TIM2->CNT - run.start) / 64000;
    unsigned j = t < 2000 ? t / 500 : 3;
    int f = t < 2000 ? t - j * 500 : 500;
    for (unsigned i = 0; i < 2; i++) {
        auto &s = servo::sample(i);
        int d = waypoints[j][i] + (waypoints[j + 1][i] - waypoints[j][i]) * f / 500;
        if (home[i] > 2047) d = -d;
        if (s.status || s.position_raw < home[i] - 150 || s.position_raw > home[i] + 150 ||
            s.current_raw > 600 || s.current_raw < -600) {
            ++run.errors;
            control::disable();
            phase = Phase::stopping;
            return;
        }
        targets[i] = {uint16_t(home[i] + d), 280, 7};
    }
    control::set_targets(targets);
    if ((t >= last_point + 30 || !run.points) && run.points < 80) {
        run.path[run.points++] = {t, servo::sample(0).position_raw, servo::sample(1).position_raw,
                                  int16_t(targets[0].position), int16_t(targets[1].position)};
        last_point = t;
    }
}
} // namespace

void bench_process() {
    if (!job) {
        if (run.command) start();
        return;
    }
    if (job <= 3) {
        if (!servo::pending()) return;
        servo::process();
        if (servo::busy()) return;
        if (servo::reply().result == servo::Result::ok)
            measure(true);
        else
            ++run.errors;
        if (expired())
            finish();
        else
            fast_read();
        return;
    }
    if (phase == Phase::retry_off) {
        servo::process();
        if (!servo::busy()) {
            phase = Phase::off1;
            servo::read(ids[0], 40, 1);
        }
        return;
    }
    if (phase == Phase::check1 || phase == Phase::check2 || phase == Phase::off1 ||
        phase == Phase::off2) {
        setup_or_verify();
        return;
    }
    if (!control::pending()) return;
    Event e = control::process();
    if (e == Event::error) {
        ++run.errors;
        if (job == 4) {
            finish();
            return;
        }
        if (phase == Phase::stopping) {
            snapshot();
            servo::sync_torque(ids, 2, false);
            phase = Phase::retry_off;
            return;
        }
        control::disable();
        phase = Phase::stopping;
    } else if (e == Event::enabled) {
        phase = Phase::active;
        reset_meters();
    } else if (e == Event::disabled) {
        bus::periodic(0);
        phase = Phase::off1;
        servo::read(ids[0], 40, 1);
        return;
    } else if (phase == Phase::active && (e == Event::feedback || e == Event::written)) {
        measure(e == Event::feedback);
        if (expired()) {
            if (job == 4) {
                finish();
                return;
            }
            snapshot();
            phase = Phase::stopping;
            control::disable();
        } else if (job == 5 && e == Event::feedback)
            trajectory();
    }
    control::dispatch();
}
