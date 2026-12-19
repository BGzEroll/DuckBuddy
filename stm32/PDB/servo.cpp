#include "servo.h"
#include "bus.h"
#include "timebase.h"
#include "units.h"
#include <string.h>

namespace servo {
#if PROFILE
Profile profile;
StreamMetrics streaming;
#endif
namespace {
constexpr float angle = 6.28318530718f / 4096;
constexpr float speed = 0.732f * 6.28318530718f / 60;
constexpr uint32_t bauds[] = {1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400};
constexpr uint8_t ping_op = 1, read_op = 2, write_op = 3, sync_read_op = 0x82, sync_write_op = 0x83;
constexpr uint8_t id_reg = 5, baud_reg = 6, mode_reg = 33, lock_reg = 55;

Reply response;
Group groups[2];
const Group *volatile published;
Group *stage;
const uint8_t *request;
unsigned sent, payload, expected, decoded;
bool decode_feedback, segmented;
Result partial;
uint8_t readers[2][8 + max_count], writer[bus::MaxTx];
unsigned write_count;
uint8_t write_base;
bool config_ack;
enum class Config { none, power, unlock, program, settle, lock, verify_value, verify_lock };
Config config;
uint8_t config_id, field, value;
Result config_error;
using bus::tx;

bool available() { return response.result != Result::busy; }
uint8_t checksum(const uint8_t *p, unsigned n) {
    uint8_t sum = 0;
    while (n--) sum += *p++;
    return ~sum;
}
void start(const uint8_t *frame, unsigned size, unsigned bytes, unsigned replies, bool feedback) {
    request = frame;
    sent = size;
    payload = bytes;
    expected = replies;
    response.result = Result::busy;
    response.length = response.error = 0;
    response.id = frame[2];
    decode_feedback = feedback;
    segmented = feedback || frame[4] == sync_read_op;
    decoded = 0;
    partial = Result::ok;
    if (feedback) stage = &groups[published == groups];
    bus::start(frame, size, bytes + 6, replies);
}
void submit(uint8_t id, uint8_t op, unsigned params, unsigned bytes, unsigned replies = 1) {
    tx[0] = tx[1] = 255;
    tx[2] = id;
    tx[3] = params + 2;
    tx[4] = op;
    tx[params + 5] = checksum(tx + 2, params + 3);
    start(tx, params + 6, bytes, replies, false);
}
void read_reg(uint8_t id, uint8_t addr, uint8_t len) {
    tx[5] = addr;
    tx[6] = len;
    submit(id, read_op, 2, len);
}
void byte_write(uint8_t id, uint8_t addr, uint8_t v) {
    tx[5] = addr;
    tx[6] = v;
    submit(id, write_op, 2, 0, config == Config::none || config_ack);
}
void encode(uint8_t *dest, Goal target) {
    static_assert(sizeof(Goal) == 6);
    memcpy(dest, &target, 6); // STM32 小端
}

uint16_t le(const uint8_t *p) { return p[0] | (uint16_t(p[1]) << 8); }
int16_t signed_word(uint16_t raw, unsigned sign = 0x8000) {
    int mag = raw & (sign - 1);
    return raw & sign ? -mag : mag;
}
void decode(Feedback &s, const uint8_t *p, uint32_t cycles) {
    s.received_us = clock64::microseconds(cycles);
    s.id = p[2];
    p += 5;
    s.position_raw = signed_word(le(p));
    s.speed_raw = signed_word(le(p + 2));
    s.current_raw = signed_word(le(p + 13));
    s.load = signed_word(le(p + 4), 0x400);
    s.position = scaled_constant(s.position_raw, angle);
    s.velocity = scaled_constant(s.speed_raw, speed);
    s.target = scaled_constant(signed_word(le(p + 11)), angle);
    s.voltage = scaled_constant(p[6], 0.1f);
    s.temperature = p[7];
    s.movement = p[10];
    s.status = p[9];
}

bool echo_ok() {
    if (memcmp(request, bus::rx, sent)) return false;
#if PROFILE
    ++profile.echoes;
#endif
    return true;
}

Result packet(const uint8_t *p, unsigned bytes, uint8_t wanted) {
    if (p[0] != 255 || p[1] != 255 || p[3] != bytes + 2) return Result::frame;
    if (p[2] != wanted && !(request[4] == ping_op && wanted == broadcast) &&
        !(config == Config::program && field == id_reg && p[2] == value))
        return Result::frame;
    if (checksum(p + 2, bytes + 3) != p[bytes + 5]) return Result::checksum;
    response.id = p[2];
    response.error = p[4];
    return p[4] ? Result::device : Result::ok;
}

void consume() {
    if (!decoded && !echo_ok()) partial = Result::echo;
    const unsigned i = decoded;
    const uint8_t *p = raw(i);
    uint8_t id = request[4] == sync_read_op ? request[7 + i] : request[2];
    if (partial == Result::ok) partial = packet(p, payload, id);
    if (partial == Result::ok && decode_feedback) {
        decode(stage->items[i], p, bus::stamps[i]);
        stage->target_raw[i] = signed_word(le(p + 5 + 11));
    }
    decoded++;
#if PROFILE
    if (i == 0) {
        streaming.first_done = TIM2->CNT;
        if (bus::received() < expected) streaming.overlapped++;
    }
#endif
}

Result finish(bus::Completion event) {
    response.received_us = clock64::microseconds(event.cycles);
    if (event.line_error) return Result::line;
    if (event.timeout) return Result::timeout;
    if (event.count != sent + expected * (payload + 6)) return Result::frame;
    if (partial != Result::ok) return partial;
    if (decode_feedback) {
        stage->updated = (1u << expected) - 1;
        stage->received_us = response.received_us;
        stage->sequence = published ? published->sequence + 1 : 1;
        stage->count = expected;
        __DMB();
        published = stage;
    } else if (segmented) {
        response.data = raw(0) + 5;
        response.length = payload;
    } else {
        if (!echo_ok()) return Result::echo;
        if (expected) {
            auto status = packet(bus::rx + sent, payload, request[2]);
            if (status != Result::ok) return status;
            response.length = payload;
            response.data = bus::rx + sent + 5;
        }
    }
    return Result::ok;
}

bool configure(uint8_t id, uint8_t reg, uint8_t v) {
    if (!available() || id >= broadcast) return false;
    config = Config::power;
    config_id = id;
    field = reg;
    value = v;
    config_error = Result::ok;
    read_reg(id, 5, 36); // 一次检查 ID、应答级别、原值及扭矩开关
    return true;
}
void advance(Result result) {
    if (config == Config::program) {
        // 改地址/速率可能使旧参数下的 ACK 消失，最终按新参数回读。
        if (result != Result::ok &&
            !(result == Result::timeout && (field == baud_reg || field == id_reg || field == 8)))
            config_error = result;
        if (config_error == Result::ok) {
            if (field == id_reg) config_id = value;
            if (field == baud_reg) bus::set_baud(bauds[value]);
        }
        config = Config::settle;
        bus::wait_us(10000);
        return;
    }
    if (result == Result::ok) {
        switch (config) {
        case Config::power:
            if (response.data[40 - 5]) {
                result = Result::powered;
                break;
            }
            config_ack = response.data[8 - 5] != 0;
            if (response.data[field - 5] == value) break;
            config = Config::unlock;
            byte_write(config_id, lock_reg, 0);
            return;
        case Config::unlock:
            config = Config::program;
            // HD-1910 对地址 8 的本次写入就按新等级决定是否发送 ACK。
            if (field == 8) config_ack = value != 0;
            byte_write(config_id, field, value);
            return;
        case Config::settle:
            config = Config::lock;
            byte_write(config_id, lock_reg, 1);
            return;
        case Config::lock:
            config = Config::verify_value;
            read_reg(config_id, field, 1);
            return;
        case Config::verify_value:
            if (response.data[0] != value) config_error = Result::verify;
            config = Config::verify_lock;
            read_reg(config_id, lock_reg, 1);
            return;
        case Config::verify_lock:
            result = response.data[0] == 1 ? config_error : Result::verify;
            break;
        default:
            break;
        }
    } else if (config == Config::unlock) {
        config_error = result;
        config = Config::lock;
        byte_write(config_id, lock_reg, 1);
        return;
    }
    config = Config::none;
    response.result = result;
}
} // namespace

void init(uint32_t baud) { bus::init(baud); }
bool probe(uint32_t baud) {
    if (!available()) return false;
    bus::set_baud(baud);
    return ping(broadcast);
}
#if BENCH == 2
unsigned policy;
#endif
bool pending() {
#if BENCH == 2
    if (policy) return bus::pending();
#endif
    return bus::pending() || (segmented && decoded < bus::received());
}
const uint8_t *raw(unsigned index) { return bus::rx + sent + index * (payload + 6); }
uint32_t received_us(unsigned index) { return clock64::microseconds(bus::stamps[index]); }
unsigned consumed() { return decoded; }
bool busy() { return !available(); }
const Reply &reply() { return response; }
const Group *group() { return published; }
const Feedback &sample(unsigned index) { return published->items[index]; }
const Feedback *incoming(unsigned index) {
    return decode_feedback && partial == Result::ok && index < decoded ? stage->items + index : nullptr;
}
void process() {
    if (!pending()) return;
#if PROFILE
    uint32_t begin = TIM2->CNT;
#endif
    if (segmented && decoded < bus::received()) {
        __DMB();
        consume();
#if BENCH == 2
        if (policy == 2)
            while (decoded < bus::received()) consume();
#endif
    }
    // 即使多个包同时就绪，每次也只处理一个，然后让主循环消费 IMU。
    const bool done = bus::pending() && (!segmented || decoded == bus::received());
    if (done) {
        auto event = bus::finish();
        Result result = config == Config::settle ? Result::ok : finish(event);
        segmented = decode_feedback = false;
#if PROFILE
        profile.end = event.cycles;
        ++profile.transactions;
#endif
        if (config != Config::none)
            advance(result);
        else
            response.result = result;
    }
#if PROFILE
    uint32_t end = TIM2->CNT;
    if (done) profile.published = end;
    ++streaming.slices;
    profile.parse_cycles += end - begin;
    if (end - begin > profile.parse_peak) profile.parse_peak = end - begin;
#endif
}
bool ping(uint8_t id) {
    if (!available() || id > broadcast) return false;
    submit(id, ping_op, 0, 0);
    return true;
}
bool read(uint8_t id, uint8_t address, uint8_t length) {
    if (!available() || !length || length > 253 || address + length > 256 || id >= broadcast)
        return false;
    read_reg(id, address, length);
    return true;
}
static bool write_data(uint8_t opcode, uint8_t id, uint8_t addr, const uint8_t *data, unsigned n,
                       bool ack) {
    if (!available() || id > broadcast || !n || n > sizeof tx - 7 || addr + n > 256) return false;
    tx[5] = addr;
    memcpy(tx + 6, data, n);
    submit(id, opcode, n + 1, 0, ack && id != broadcast);
    return true;
}
bool write(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t n, bool ack) {
    return write_data(write_op, id, addr, data, n, ack);
}
bool reg_write(uint8_t id, uint8_t addr, const uint8_t *data, unsigned n, bool ack) {
    return write_data(4, id, addr, data, n, ack);
}
bool action(uint8_t id, bool ack) {
    if (!available() || id > broadcast) return false;
    submit(id, 5, 0, 0, ack && id != broadcast);
    return true;
}

bool feedback(uint8_t id) {
    if (!available() || id >= broadcast) return false;
    if (tx[4] != read_op || tx[2] != id || tx[5] != 56 || tx[6] != feedback_size) {
        tx[0] = tx[1] = 255;
        tx[2] = id;
        tx[3] = 4;
        tx[4] = read_op;
        tx[5] = 56;
        tx[6] = feedback_size;
        tx[7] = checksum(tx + 2, 5);
    }
    start(tx, 8, feedback_size, 1, true);
    return true;
}
bool sync_read_regs(const uint8_t *list, unsigned count, uint8_t address, unsigned length) {
    if (!available() || !count || count > max_count || !length || length > 253 ||
        address + length > 256 || 8 + count * (length + 7) > sizeof bus::rx)
        return false;
    auto &reader = readers[address == 56];
    if (reader[3] != count + 4 || reader[5] != address || reader[6] != length ||
        memcmp(reader + 7, list, count)) {
        for (unsigned i = 0; i < count; ++i) {
            if (list[i] >= broadcast || memchr(list, list[i], i)) return false;
        }
        reader[0] = reader[1] = 255;
        reader[2] = broadcast;
        reader[3] = count + 4;
        reader[4] = sync_read_op;
        reader[5] = address;
        reader[6] = length;
        memcpy(reader + 7, list, count);
        reader[7 + count] = checksum(reader + 2, 5 + count);
    }
    start(reader, 8 + count, length, count, address == 56 && length == feedback_size);
    return true;
}
bool sync_read(const uint8_t *list, unsigned count) {
    return sync_read_regs(list, count, 56, feedback_size);
}
bool sync_write_regs(uint8_t address, unsigned length, const uint8_t *entries, unsigned count) {
    if (!available() || !count || count > max_count || !length || length > 250 ||
        address + length > 256 || count * (length + 1) > 251)
        return false;
    const unsigned bytes = count * (length + 1);
    tx[0] = tx[1] = 255;
    tx[2] = broadcast;
    tx[3] = bytes + 4;
    tx[4] = sync_write_op;
    tx[5] = address;
    tx[6] = length;
    uint8_t check = checksum(tx + 2, 5);
    if (entries == tx + 7) {
        tx[7 + bytes] = checksum(tx + 2, 5 + bytes);
        start(tx, bytes + 8, 0, 0, false);
        return true;
    }
    auto dest = tx + 7;
    // 紧凑目标来自上层原始帧，一次遍历同时组包和校验，不经过浮点目标结构。
    for (unsigned i = 0; i < count; i++) {
        if (*entries >= broadcast) return false;
        auto copy = [&](unsigned n) {
            while (n--) {
                uint8_t b = *entries++;
                *dest++ = b;
                check -= b;
            }
        };
        if (length == 6)
            copy(7);
        else if (length == 7)
            copy(8);
        else
            copy(length + 1);
    }
    *dest = check;
    start(tx, bytes + 8, 0, 0, false);
    return true;
}

Goal goal(float radians, uint16_t limit_raw, float speed_rad_s) {
    auto bounded = [](float x, unsigned max) -> uint16_t {
        return x <= 0 ? 0 : x >= max ? max : uint16_t(x + 0.5f);
    };
    return {bounded(radians * (1.0f / angle), 4095), limit_raw,
            bounded(speed_rad_s * (1.0f / speed), 32767)};
}
bool set_goal(uint8_t id, Goal target) {
    if (!available() || id >= broadcast) return false;
    tx[5] = 42;
    encode(tx + 6, target);
    submit(id, write_op, 7, 0);
    return true;
}
bool prepare_write(const uint8_t *list, const Goal *targets, unsigned count) {
    if (!count || count > max_count || (busy() && request == writer)) return false;
    bool changed = count != write_count;
    for (unsigned i = 0; !changed && i < count; i++) changed = writer[7 + 7 * i] != list[i];
    if (changed) {
        write_count = count;
        writer[0] = writer[1] = 255;
        writer[2] = broadcast;
        writer[3] = 4 + 7 * count;
        writer[4] = sync_write_op;
        writer[5] = 42;
        writer[6] = 6;
        write_base = checksum(writer + 2, 5);
        for (unsigned i = 0; i < count; i++) {
            writer[7 + 7 * i] = list[i];
            write_base -= list[i];
        }
    }
    uint8_t sum = write_base;
    for (unsigned i = 0; i < count; i++) {
        uint8_t *p = writer + 8 + 7 * i;
        encode(p, targets[i]);
        for (unsigned j = 0; j < 6; j++) sum -= p[j];
    }
    writer[7 + 7 * count] = sum;
    return true;
}
bool send_prepared() {
    if (!available() || !write_count) return false;
    start(writer, 8 + 7 * write_count, 0, 0, false);
    return true;
}
bool sync_write(const uint8_t *list, const Goal *targets, unsigned count) {
    return available() && prepare_write(list, targets, count) && send_prepared();
}
bool sync_torque(const uint8_t *list, unsigned count, bool on) {
    if (!available() || !count || count > max_count) return false;
    tx[5] = 40;
    tx[6] = 1;
    for (unsigned i = 0; i < count; i++) {
        tx[7 + 2 * i] = list[i];
        tx[8 + 2 * i] = on;
    }
    submit(broadcast, sync_write_op, 2 + 2 * count, 0, 0);
    return true;
}
bool torque(uint8_t id, bool on) {
    if (!available() || id == broadcast) return false;
    byte_write(id, 40, on);
    return true;
}
bool set_id(uint8_t id, uint8_t v) { return v < broadcast && configure(id, id_reg, v); }
bool set_baud(uint8_t id, uint8_t index) { return index < 8 && configure(id, baud_reg, index); }
bool set_level(uint8_t id, uint8_t level) { return level <= 1 && configure(id, 8, level); }
bool set_mode(uint8_t id, uint8_t mode) { return mode <= 4 && configure(id, mode_reg, mode); }
} // namespace servo
