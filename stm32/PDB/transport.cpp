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
constexpr uint8_t include_imu = 1;
enum Command : uint8_t {
    Ping = 1,
    Read = 2,
    Write = 3,
    RegWrite = 4,
    Action = 5,
    Exchange = 0x20,
    Info = 0x21,
    Health = 0x22,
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
struct Cycle {
    uint16_t writes, slow;
    uint8_t count, total, slow_width, slow_ids[servo::max_count];
    bool secondary;
};
Cycle cycle;
uint32_t completed, failures;
uint16_t written;
uint32_t granted;
alignas(4) uint8_t wire[bus::MaxResponse];
unsigned used, code;

void crc_start() { CRC->CR = CRC_CR_POLYSIZE_0 | CRC_CR_RESET; }
inline void feed(uint8_t b) { *reinterpret_cast<volatile uint8_t *>(&CRC->DR) = b; }

// 反相 COBS。线上不出现 FF，避免内嵌的原始舵机数据形成飞特帧头。
unsigned unpack(unsigned n) {
    auto p = bus::rx;
    // HAT 换向时首个零字节可能读成 80h。它在帧外，帧本身仍以 D5 51 开始。
    if (n && (p[0] == 0 || p[0] == 0x80)) {
        ++p;
        --n;
    }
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
            bus::rx[out++] = byte;
            feed(byte);
        }
        if (run < 255 && i != n) {
            bus::rx[out++] = 255;
            feed(255);
        }
    }
    // 请求附大端 CRC16，连同 CRC 送入外设后的余数为零。
    return out >= 6 && bus::rx[0] == address && CRC->DR == 0 ? out - 2 : 0;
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
#if TELEMETRY && !BENCH
    if (devices && feedback) diagnostics::update();
    if (op == Exchange && flags) diagnostics::cycle(wire, used, sequence, read_ids, cycle.total);
#endif
    bus::respond(wire, used);
}

void reply(uint8_t result, uint8_t error = 0) {
    if (result) {
        ++failures;
        devices = width = flags = 0;
    }
    const bool group = devices && feedback;
    if (!imu::get_axes() || !imu::get_fusion()) flags &= ~include_imu;

    code = 4;
    used = 5;
    crc_start();
    put(address);
    put(op);
    put(sequence);
    put(result);
    put(error);
    put(granted);
    put(op == Exchange ? completed + (result == 0) : group ? servo::group()->sequence : 0u);
    put(uint16_t(width ? (1u << devices) - 1 : 0));
    put(devices);
    put(width);
    put(flags);
    if (op == Exchange) {
        put(written);
        put(uint16_t(result ? 0 : cycle.slow));
        put(uint8_t(result ? 0 : cycle.slow_width));
    }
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
    if (op == Info) {
        put(uint8_t(2));
        put(uint8_t(servo::max_count));
        put(uint16_t(bus::MaxResponse));
        put(uint32_t(1000000));
    } else if (op == Health) {
        put(clock64::now());
        put(completed);
        put(failures);
        put(imu::get_axes() ? imu::get_axes()->sequence : 0u);
        put(imu::get_fusion() ? imu::get_fusion()->sequence : 0u);
    }
    if (index < devices && width) {
        if (op == SyncRead && index - first == batch) {
            first = index;
            state = State::servo;
            if (!read_batch()) reply(1);
            return;
        }
        auto p = servo::raw(index - first);
        if (op != Exchange) put(p[2]);
        put(servo::received_us(index - first));
        append(p + 5, width);
        ++index;
        return;
    }
    if (op == Exchange && flags) {
        if (cycle.count && !cycle.secondary) {
            cycle.secondary = true;
            width = cycle.slow_width;
            index = 0;
            devices = cycle.count;
            state = State::servo;
            if (!servo::sync_read_regs(cycle.slow_ids, devices, width == 2 ? 69 : 62, width)) reply(1);
            return;
        }
        ++completed;
    }
    if (flags & include_imu) {
        put(imu::tick_us());
        append(imu::get_axes(), offsetof(imu::SixAxis, sequence) + 4);
        append(imu::get_fusion(), offsetof(imu::Fusion, sequence) + 4);
    }
    finish();
}

// 事务进行中在非活动的 wire 缓冲逐包编码，收到错误时重建失败帧。
bool start_feedback() {
    if (!servo::sync_read_regs(read_ids, devices, 56, width)) return false;
    reply(0);
    state = State::servo;
    return true;
}

bool exchange(const uint8_t *p, unsigned n) {
    // 读写掩码均按本次 ID 表索引，不绑定物理关节。
    if (n < 8 || p[0] & 0xe0 || !imu::get_axes() || !imu::get_fusion()) return false;
    const unsigned bytes = p[1];
    width = p[0] & 15;
    if (width != 2 && width != 4 && width != 6 && width != 15) return false;
    cycle.writes = p[2] | p[3] << 8;
    cycle.slow = p[4] | p[5] << 8;
    cycle.slow_width = !cycle.slow ? 0 : (p[0] & 16) ? 2 : 9;
    cycle.secondary = false;
    cycle.count = 0;
    const unsigned nw = __builtin_popcount(cycle.writes);
    const unsigned num = p[6];
    if (n != 7 + num + nw * bytes || !num || num > servo::max_count ||
        ((cycle.writes | cycle.slow) >> num) || (width == 15 && cycle.slow))
        return false;
    if (nw && bytes != 1 && bytes != 2 && bytes != 6 && bytes != 7) return false;
    cycle.total = devices = num;
    flags = include_imu;
    // 在发起任何写事务前检查整个列表。
    {
        for (unsigned i = 0; i < num; ++i)
            if (p[7 + i] >= servo::broadcast || memchr(p + 7, p[7 + i], i)) return false;
        memcpy(read_ids, p + 7, num);
    }
    const uint8_t *values = p + 7 + num;
    uint8_t *out = bus::tx + 7;
    for (unsigned i = 0; i < num; ++i) {
        if (cycle.slow & (1u << i)) cycle.slow_ids[cycle.count++] = read_ids[i];
        if (!(cycle.writes & (1u << i))) continue;
        *out++ = read_ids[i];
        memcpy(out, values, bytes);
        out += bytes;
        values += bytes;
    }
    if (nw) {
        state = State::write_first;
        return servo::sync_write_regs(bytes == 1 ? 40 : bytes == 7 ? 41 : 42, bytes, bus::tx + 7, nw);
    }
    return start_feedback();
}

bool submit(const uint8_t *p, unsigned n) {
    state = State::servo;
    devices = width = flags = 0;
    feedback = false;
    first = 0;
    written = 0;
    if (op == Exchange) return exchange(p, n);
    if ((op == Info || op == Health) && !n) {
        reply(0);
        return true;
    }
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
    if (op == Exchange && state == State::servo && index < servo::consumed()) {
        put(servo::received_us(index));
        append(servo::raw(index) + 5, width);
        ++index;
    }
    if (servo::busy()) {
        if (servo::pending()) bus::notified = true;
        return;
    }
    auto &r = servo::reply();
    // 无 ACK 同步写只有 USART TC 或超时会结束。即使回显出错也保留已发送的事实。
    if (state == State::write_first && r.result != servo::Result::timeout) written = cycle.writes;
    if (r.result != servo::Result::ok) {
        reply(uint8_t(r.result), r.error);
        return;
    }
    if (state == State::write_first && devices) {
        state = State::servo;
        if (!start_feedback()) reply(1);
        return;
    }
    if (first || op == Exchange)
        state = State::pack;
    else
        reply(0);
}
} // namespace transport
