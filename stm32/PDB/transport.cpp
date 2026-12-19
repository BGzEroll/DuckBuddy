#include "transport.h"
#include "bus.h"
#include "servo.h"
#include "timebase.h"
#include "imu.h"
#include <stddef.h>
#include <string.h>
#if TELEMETRY && !BENCH
#include "diagnostics.h"
#endif

namespace transport {
namespace {
constexpr uint8_t address = 200;
constexpr uint8_t include_imu = 1, shared_feedback = 2;
enum Command : uint8_t {
    Ping = 1,
    Read = 2,
    Write = 3,
    RegWrite = 4,
    Action = 5,
    Exchange = 16,
    Imu = 17,
    Configure = 18,
    SyncRead = 0x82,
    SyncWrite = 0x83
};
enum class State { listen, write_first, servo, pack };
State state;
uint8_t op, flags, read_ids[servo::max_count], devices, width, index;
uint8_t reg_start, batch, first;
uint16_t sequence;
bool feedback;
uint32_t granted;
alignas(4) uint8_t wire[bus::MaxResponse];
unsigned used, code;

void crc_start() { CRC->CR = CRC_CR_POLYSIZE_0 | CRC_CR_RESET; }
inline void feed(uint8_t b) { *reinterpret_cast<volatile uint8_t *>(&CRC->DR) = b; }

// 反相 COBS。线上不出现 FF，避免内嵌的原始舵机数据形成飞特帧头。
unsigned unpack(unsigned n) {
    auto p = bus::rx;
    if (n < 11 || p[0] != 0xd5 || p[1] != 0x51 || p[2] >= 128 || p[3] >= 128 ||
        n != (p[2] | unsigned(p[3]) << 7))
        return 0;
    unsigned out = 0;
    crc_start();
    for (unsigned i = 4; i < n;) {
        const unsigned run = 255 - p[i++];
        if (!run || i + run - 1 > n) return 0;
        for (unsigned j = 1; j < run; ++j) {
            uint8_t byte = p[i++];
            if (byte == 255) return 0;
            p[out++] = byte;
            feed(byte);
        }
        if (run < 255 && i != n) {
            p[out++] = 255;
            feed(255);
        }
    }
    // 请求附大端 CRC16，连同 CRC 送入外设后的余数为零。
    return out >= 6 && p[0] == address && CRC->DR == 0 ? out - 2 : 0;
}
inline void encode(uint8_t b) {
    if (b == 255) {
        wire[code] = 255 - (used - code);
        code = used++;
    } else {
        wire[used++] = b;
        if (used - code == 255) {
            wire[code] = 0;
            code = used++;
        }
    }
}
void append(const void *data, unsigned n) {
    const auto *p = static_cast<const uint8_t *>(data);
    while (n--) {
        const uint8_t b = *p++;
        feed(b);
        encode(b);
    }
}
template <typename T> void put(T x) { append(&x, sizeof x); }

void finish() {
    const unsigned crc = CRC->DR;
    encode(crc >> 8);
    encode(crc);
    wire[code] = 255 - (used - code);
    wire[0] = 0xd5;
    wire[1] = 0x52; // 唯一完成帧
    wire[2] = used & 127;
    wire[3] = used >> 7;
    state = State::listen;
    bus::respond(wire, used);
#if TELEMETRY && !BENCH
    if (devices && feedback) diagnostics::update(true);
#endif
}

void reply(uint8_t result, uint8_t error = 0) {
    if (result) devices = width = flags = 0;
    const bool group = devices && feedback;
    if (!imu::get_axes() || !imu::get_fusion()) flags &= ~include_imu;
    if (flags & shared_feedback) width = 0;
    code = 4;
    used = 5;
    crc_start();
    put(address);
    put(op);
    put(sequence);
    put(result);
    put(error);
    put(granted);
    put(group ? servo::group()->sequence : 0u);
    put(uint16_t((1u << devices) - 1));
    put(devices);
    put(width);
    put(flags);
    index = 0;
    state = State::pack;
}
// 长应答的末端时隙在台架上出现重叠。限制一组的应答总线时长，15 × 21 B 仍一次完成。
bool read_batch() {
    unsigned count = devices - first;
    if (count > batch) count = batch;
    return servo::sync_read_regs(read_ids + first, count, reg_start, width);
}
void pack() {
    if (index < devices) {
        if (op == SyncRead && index - first == batch) {
            first = index;
            state = State::servo;
            if (!read_batch()) reply(1);
            return;
        }
        auto p = servo::raw(index - first);
        put(p[2]);
        put(servo::received_us(index - first));
        append(p + 5, width);
        ++index;
        return;
    }
    if (flags & include_imu) {
        put(imu::tick_us());
        append(imu::get_axes(), offsetof(imu::SixAxis, sequence) + 4);
        append(imu::get_fusion(), offsetof(imu::Fusion, sequence) + 4);
    }
    finish();
}

bool exchange(const uint8_t *p, unsigned n) {
    // 可分别指定读列表和写列表。写集合由主机挑选，可只发变化项。
    if (n < 5 || p[0] > 3) return false;
    feedback = true;
    flags = p[0];
    devices = p[1];
    unsigned count = p[2], reg = p[3], bytes = p[4];
    if (devices > servo::max_count || count > servo::max_count || n != 5 + devices + count * (bytes + 1))
        return false;
    width = devices ? servo::feedback_size : 0;
    memcpy(read_ids, p + 5, devices);
    if (count) {
        if (!((reg == 41 && bytes == 7) || (reg == 42 && bytes == 6) || (reg == 40 && bytes == 1)))
            return false;
        for (unsigned i = 0; i < devices; ++i)
            if (read_ids[i] >= servo::broadcast || memchr(read_ids, read_ids[i], i)) return false;
        state = State::write_first;
        return servo::sync_write_regs(reg, bytes, p + 5 + devices, count);
    }
    if (devices) return servo::sync_read(read_ids, devices);
    reply(0);
    return true;
}

bool submit(const uint8_t *p, unsigned n) {
    state = State::servo;
    devices = width = flags = 0;
    feedback = false;
    first = 0;
    if (op == Exchange) return exchange(p, n);
    if (op == Imu && !n) {
        flags = include_imu;
        reply(0);
        return true;
    }
    if (!n) return false;
    uint8_t id = p[0];
    switch (op) {
    case Ping:
        return n == 1 && id < servo::broadcast && servo::ping(id);
    case Read:
        if (n != 3) return false;
        devices = 1;
        width = p[2];
        return servo::read(id, p[1], width);
    case Write:
    case RegWrite:
        if (n < 4 || n > 255 || p[2] > 1) return false;
        return op == Write ? servo::write(id, p[1], p + 3, n - 3, p[2])
                           : servo::reg_write(id, p[1], p + 3, n - 3, p[2]);
    case Action:
        return n == 2 && p[1] <= 1 && servo::action(id, p[1]);
    case SyncRead:
        if (n < 3 || n != 3u + p[2] || unsigned(p[2]) * (p[1] + 5) > 1380) return false;
        devices = p[2];
        width = p[1];
        feedback = p[0] == 56 && width == servo::feedback_size;
        if (!devices || devices > servo::max_count) return false;
        reg_start = p[0];
        batch = 420 / (width + 6);
        memcpy(read_ids, p + 3, devices);
        if (batch < devices) {
            for (unsigned i = 0; i < devices; ++i)
                if (read_ids[i] >= servo::broadcast || memchr(read_ids, read_ids[i], i)) return false;
        }
        return read_batch();
    case SyncWrite:
        return n >= 3 && n == 3u + p[2] * (1u + p[1]) && servo::sync_write_regs(p[0], p[1], p + 3, p[2]);
    case Configure:
        if (n != 3) return false;
        if (p[1] == 33) return servo::set_mode(id, p[2]);
        if (p[1] == 5) return servo::set_id(id, p[2]);
        if (p[1] == 8) return servo::set_level(id, p[2]);
        return false;
    default:
        return false;
    }
}
} // namespace

void init() {
    RCC->AHBENR |= RCC_AHBENR_CRCEN;
    CRC->CR = CRC_CR_POLYSIZE_0;
    CRC->POL = 0x1021;
    CRC->INIT = 0xffff;
    bus::listen();
}
bool pending() { return bus::notified || state == State::pack; }

void process() {
    bus::notified = false;
    if (state == State::pack) {
        pack();
        return;
    }
    if (state == State::listen) {
        if (!bus::pending()) return;
        auto event = bus::finish();
        unsigned n = unpack(event.count);
        if (!n) {
            bus::listen();
            return;
        }
        granted = clock64::microseconds(event.cycles);
        op = bus::rx[1];
        sequence = bus::rx[2] | (bus::rx[3] << 8);
        if (!submit(bus::rx + 4, n - 4)) reply(1);
        return;
    }
    servo::process();
    if (servo::busy()) {
        if (servo::pending()) bus::notified = true;
        return;
    }
    auto &r = servo::reply();
    if (r.result != servo::Result::ok) {
        reply(uint8_t(r.result), r.error);
        return;
    }
    if (state == State::write_first && devices) {
        state = State::servo;
        if (!servo::sync_read(read_ids, devices)) reply(1);
        return;
    }
    if (first)
        state = State::pack;
    else
        reply(0);
}
} // namespace transport
