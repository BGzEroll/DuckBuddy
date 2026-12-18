#include "servo.h"
#include "bus.h"
#include "timebase.h"
#include "units.h"
#include <string.h>

namespace servo {
#if PROFILE
Profile profile;
#endif
namespace {
constexpr float angle = 6.28318530718f / 4096;
constexpr float speed = 0.732f * 6.28318530718f / 60;
constexpr float amp = 0.00065f; // DuckBuddy HD-1910 配置，不使用 HL-2915 的系数
constexpr uint32_t bauds[] = {1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400};
constexpr uint8_t ping_op = 1, read_op = 2, write_op = 3, sync_read_op = 0x82, sync_write_op = 0x83;
constexpr uint8_t id_reg = 5, baud_reg = 6, mode_reg = 33, lock_reg = 55;

Reply response;
Feedback samples[max_count];
const Feedback *volatile published;
uint8_t ids[max_count];
unsigned sent, payload, expected;
bool decode_feedback;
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
void submit(uint8_t id, uint8_t op, unsigned params, unsigned bytes, unsigned replies = 1) {
    sent = params + 6;
    payload = bytes;
    expected = replies;
    response.result = Result::busy;
    response.length = response.error = 0;
    response.id = id;
    decode_feedback = false;
    tx[0] = tx[1] = 255;
    tx[2] = id;
    tx[3] = params + 2;
    tx[4] = op;
    tx[sent - 1] = checksum(tx + 2, sent - 3);
    if (op != sync_read_op) ids[0] = id;
    bus::start(sent, replies * (6 + bytes), replies);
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

uint16_t le(unsigned i) { return bus::byte(i) | (uint16_t(bus::byte(i + 1)) << 8); }
int signed_word(uint16_t raw, unsigned sign = 0x8000) {
    int mag = raw & (sign - 1);
    return raw & sign ? -mag : mag;
}
Feedback decode(uint8_t id, unsigned offset, uint32_t stamp) {
    const int16_t pos = signed_word(le(offset));
    const int16_t vel = signed_word(le(offset + 2));
    const int16_t current = signed_word(le(offset + 13));
    const int16_t load = signed_word(le(offset + 4), 0x400);
    return {stamp,
            scale_count(pos, angle),
            scale_count(vel, speed),
            scale_count(current, amp),
            scale_count(bus::byte(offset + 6), 0.1f),
            load,
            bus::byte(offset + 7),
            bus::byte(offset + 10),
            bus::byte(offset + 9),
            id,
            pos,
            vel,
            current};
}

Result parse(bus::Completion event) {
    response.received_us = clock64::microseconds(event.cycles);
    if (event.line_error) return Result::line;
    if (event.count < sent) return Result::echo;
    for (unsigned i = 0; i < sent; i++)
        if (bus::byte(i) != tx[i]) return Result::echo;
#if PROFILE
    ++profile.echoes;
#endif
    if (event.timeout) return Result::timeout;
    if (event.count != sent + expected * (payload + 6)) return Result::frame;
    unsigned p = sent;
    for (unsigned j = 0; j < expected; j++, p += payload + 6) {
        if (bus::byte(p) != 255 || bus::byte(p + 1) != 255 || bus::byte(p + 3) != payload + 2)
            return Result::frame;
        uint8_t id = bus::byte(p + 2);
        if (id != ids[j] && !(tx[4] == ping_op && ids[j] == broadcast) &&
            !(config == Config::program && field == id_reg && id == value))
            return Result::frame;
        uint8_t sum = 0;
        for (unsigned k = 2; k < payload + 6; k++) sum += bus::byte(p + k);
        if (sum != 255) return Result::checksum;
        response.id = id;
        response.error = bus::byte(p + 4);
        if (response.error) return Result::device;
    }
    // 全部包校验通过才更新，避免多舵机组只有前半部分是新值。
    if (decode_feedback) {
        for (unsigned j = 0; j < expected; j++)
            samples[j] = decode(ids[j], sent + 5 + j * (feedback_size + 6), response.received_us);
        __DMB();
        published = samples;
    } else if (expected) {
        response.length = payload;
        for (unsigned j = 0; j < payload; j++) response.data[j] = bus::byte(sent + 5 + j);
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
        if (result != Result::ok && !(result == Result::timeout && field != mode_reg))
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
bool pending() { return bus::pending(); }
bool busy() { return !available(); }
const Reply &reply() { return response; }
const Feedback &sample(unsigned index) { return published[index]; }
void process() {
    if (!pending()) return;
    auto event = bus::finish();
#if PROFILE
    uint32_t start = TIM2->CNT;
#endif
    Result result = config == Config::settle ? Result::ok : parse(event);
#if PROFILE
    auto end = TIM2->CNT;
    profile.published = end;
    profile.end = event.cycles;
    profile.transactions++;
    profile.parse_cycles += end - start;
    if (end - start > profile.parse_peak) profile.parse_peak = end - start;
#endif
    if (config != Config::none)
        advance(result);
    else
        response.result = result;
}
bool ping(uint8_t id) {
    if (!available()) return false;
    submit(id, ping_op, 0, 0);
    return true;
}
bool read(uint8_t id, uint8_t address, uint8_t length) {
    if (!available() || !length || length > sizeof response.data || id == broadcast) return false;
    read_reg(id, address, length);
    return true;
}
bool write(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t n, bool ack) {
    if (!available() || !n || n > bus::MaxTx - 7) return false;
    tx[5] = addr;
    memcpy(tx + 6, data, n);
    submit(id, write_op, n + 1, 0, ack && id != broadcast);
    return true;
}
bool feedback(uint8_t id) {
    if (!available() || id >= broadcast) return false;
    // 同一设备周期读取复用整帧与校验和。其它事务都会在 submit 中清除标志。
    if (decode_feedback && tx[4] == read_op && ids[0] == id) {
        response.result = Result::busy;
        response.error = 0;
        bus::start(8, 6 + feedback_size, 1);
        return true;
    }
    read_reg(id, 56, feedback_size);
    decode_feedback = true;
    return true;
}
bool sync_read(const uint8_t *list, unsigned count) {
    if (!available() || !count || count > max_count) return false;
    tx[5] = 56;
    tx[6] = feedback_size;
    memcpy(tx + 7, list, count);
    memcpy(ids, list, count);
    submit(broadcast, sync_read_op, 2 + count, feedback_size, count);
    decode_feedback = true;
    return true;
}
Goal goal(float radians, float current_a, float speed_rad_s) {
    auto bounded = [](float x, unsigned max) -> uint16_t {
        return x <= 0 ? 0 : x >= max ? max : uint16_t(x + 0.5f);
    };
    return {bounded(radians * (1.0f / angle), 4095), bounded(current_a * (1.0f / amp), 2047),
            bounded(speed_rad_s * (1.0f / speed), 32767)};
}
bool set_goal(uint8_t id, Goal target) {
    if (!available() || id >= broadcast) return false;
    tx[5] = 42;
    encode(tx + 6, target);
    submit(id, write_op, 7, 0);
    return true;
}
bool sync_write(const uint8_t *list, const Goal *targets, unsigned count) {
    if (!available() || !count || count > max_count) return false;
    tx[5] = 42;
    tx[6] = 6;
    for (unsigned i = 0; i < count; i++) {
        tx[7 + i * 7] = list[i];
        encode(tx + 8 + i * 7, targets[i]);
    }
    submit(broadcast, sync_write_op, 2 + count * 7, 0, 0);
    return true;
}
bool torque(uint8_t id, bool on) {
    if (!available() || id == broadcast) return false;
    byte_write(id, 40, on);
    return true;
}
bool set_id(uint8_t id, uint8_t v) { return v < broadcast && configure(id, id_reg, v); }
bool set_baud(uint8_t id, uint8_t index) { return index < 8 && configure(id, baud_reg, index); }
bool set_mode(uint8_t id, uint8_t mode) { return mode <= 4 && configure(id, mode_reg, mode); }
} // namespace servo
