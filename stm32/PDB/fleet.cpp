// 仅 Profile BENCH=3，SWD 触发。独立主机，运行时不得接入其他主机。
#include "servo.h"
#include "bus.h"
#include "timebase.h"
#include <stddef.h>
#include <string.h>

namespace {
constexpr unsigned max_n = servo::max_count;
struct Time {
    uint32_t sum, peak;
    void add(unsigned v) {
        sum += v;
        if (peak < v) peak = v;
    }
};
struct Log {
    volatile uint32_t command;
    uint32_t count, address, width, hz, ms, done;
    uint32_t errors, skipped, reads, writes, start, elapsed, last, early, result;
    Time read, write, publish, first, span, gap, jitter, turn;
    bus::Metrics irq;
    bus::RxMetrics rx;
    servo::Profile parse;
    uint32_t mask, minimum_voltage, peak_current;
    int16_t home[max_n], far[max_n], end[max_n];
    uint16_t pad;
    uint32_t timestamps[max_n];
};
__attribute__((used)) Log report;
enum Job { Idle, Read, Write, Both, Move };
enum Step { Check, Hold, Enable, Confirm, Fetch, Send, Disable, Verify };
Step step;
Job job;
uint8_t ids[max_n];
servo::Goal goals[max_n];
unsigned n, checked;
bool running;

void snapshot() {
    if (!running) return;
    running = false;
    bus::periodic(0);
    report.elapsed = TIM2->CNT - report.start;
    report.irq = bus::metrics;
    report.rx = bus::rx_metrics;
    report.parse = servo::profile;
}
void finish() {
    snapshot();
    job = Idle;
    __DMB();
    report.done = 1;
}
void stop() {
    snapshot();
    if (job != Read) {
        step = Disable;
        servo::sync_torque(ids, n, false);
    } else
        finish();
}
void cycle() {
    if (job == Write) {
        step = Send;
        servo::send_prepared();
    } else {
        step = Fetch;
        if (!servo::sync_read_regs(ids, n, report.address, report.width)) {
            ++report.errors;
            stop();
        }
    }
}
void begin() {
    bus::metrics = {};
    bus::rx_metrics = {};
    servo::profile = {};
    running = true;
    report.start = TIM2->CNT;
    bus::periodic(report.hz);
    cycle();
}
void check_next() {
    const unsigned remaining = n - checked;
    servo::sync_read_regs(ids + checked, remaining > 5 ? 5 : remaining, 0, 71);
}
void start() {
    job = Job(report.command);
    report.command = 0;
    memset(&report.done, 0, sizeof(Log) - offsetof(Log, done));
    report.minimum_voltage = 255;
    n = report.count;
    if (!n || n > max_n || job < Read || job > Move ||
        (job == Move && (report.address != 56 || report.width != 15))) {
        ++report.errors;
        finish();
        return;
    }
    for (unsigned i = 0; i < n; ++i) ids[i] = 100 - i;
    if (job == Read)
        begin();
    else {
        step = Check;
        checked = 0;
        check_next();
    }
}
void setup() {
    switch (step) {
    case Check:
        for (unsigned j = 0; j < 5 && checked < n; ++j, ++checked) {
            unsigned i = checked;
            const auto d = servo::raw(j) + 5;
            unsigned home = d[56] | (d[57] << 8);
            if (d[3] != 10 || d[4] != 31 || d[5] != ids[i] || d[6] || d[33] || d[40] || d[55] != 1 ||
                d[65] || d[62] < 60 || d[62] > 84 || home > 4095) {
                ++report.errors;
                finish();
                return;
            }
            goals[i] = {uint16_t(home), 240, 6};
            report.home[i] = report.far[i] = home;
        }
        if (checked < n) {
            check_next();
            return;
        }
        servo::prepare_write(ids, goals, n);
        if (job == Move) {
            step = Hold;
            servo::send_prepared();
        } else
            begin();
        break;
    case Hold:
        step = Enable;
        servo::sync_torque(ids, n, true);
        break;
    case Enable:
        step = Confirm;
        servo::sync_read_regs(ids, n, 40, 1);
        break;
    case Confirm:
        for (unsigned i = 0; i < n; ++i)
            if (servo::raw(i)[5] != 1) {
                ++report.errors;
                stop();
                return;
            }
        begin();
        break;
    case Disable:
        step = Verify;
        servo::sync_read_regs(ids, n, 40, 1);
        break;
    case Verify:
        for (unsigned i = 0; i < n; ++i)
            if (servo::raw(i)[5] == 0) report.mask |= 1u << i;
        finish();
        break;
    default:
        break;
    }
}

bool trajectory() {
    const unsigned t = (TIM2->CNT - report.start) / 64000;
    const int delta = t < 450 ? t * 32 / 450 : t < 900 ? (900 - t) * 32 / 450 : 0;
    for (unsigned i = 0; i < n; ++i) {
        const auto &s = servo::sample(i);
        const int home = report.home[i];
        const int sign = home > 2047 ? -1 : 1;
        int current = s.current_raw < 0 ? -s.current_raw : s.current_raw;
        if (unsigned(current) > report.peak_current) report.peak_current = current;
        unsigned voltage = servo::raw(i)[11];
        if (voltage < report.minimum_voltage) report.minimum_voltage = voltage;
        if (s.status || voltage < 60 || current > 600 || s.position_raw < home - 60 ||
            s.position_raw > home + 60)
            return false;
        report.end[i] = s.position_raw;
        if ((s.position_raw - report.far[i]) * sign > 0) report.far[i] = s.position_raw;
        goals[i].position = home + delta * sign;
    }
    return servo::prepare_write(ids, goals, n);
}

void record() {
    auto &m = bus::metrics;
    if (step == Fetch || job == Write) {
        if (report.last && report.hz) {
            int err = int(m.start - report.last) - int(1000000 / report.hz) * 64;
            report.jitter.add(err < 0 ? -err : err);
        }
        report.last = m.start;
    }
    if (step == Fetch) {
        ++report.reads;
        report.read.add(m.end - m.start);
        report.publish.add(servo::profile.published - m.start);
        report.first.add(bus::stamps[0] - m.tx_end);
        report.span.add(m.end - bus::stamps[0]);
        if (int32_t(m.end - servo::streaming.first_done) > 0) ++report.early;
        for (unsigned i = 1; i < n; i++) report.gap.add(bus::stamps[i] - bus::stamps[i - 1]);
        if (job == Move && !trajectory()) {
            ++report.errors;
            stop();
            return;
        }
        if (job == Both || job == Move) {
            const auto end = m.end;
            step = Send;
            servo::send_prepared();
            report.turn.add(m.start - end);
            return;
        }
    } else {
        ++report.writes;
        report.write.add(m.end - m.start);
    }
    if (TIM2->CNT - report.start >= report.ms * 64000) {
        memcpy(report.timestamps, bus::stamps, 4 * n);
        stop();
    } else if (!report.hz)
        cycle();
}
} // namespace

void bench_process() {
    if (!job) {
        if (report.command) start();
        return;
    }
    if (servo::pending()) {
        servo::process();
        if (!servo::busy()) {
            if (servo::reply().result != servo::Result::ok) {
                report.result = unsigned(servo::reply().result);
                ++report.errors;
                if (step == Check || step == Disable || step == Verify)
                    finish();
                else
                    stop();
            } else if (running)
                record();
            else
                setup();
        }
    }
    if (bus::take_tick() && running) {
        if (!servo::busy())
            cycle();
        else
            ++report.skipped;
    }
}
