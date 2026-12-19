#pragma once
#include "codec.h"
#include "../imu.h"

namespace rt {
struct Mail;
}
namespace pdb {
constexpr unsigned maximum = 15;
constexpr float rad_per_count = 6.28318530718f / 4096;
constexpr float speed_unit = 0.732f * 6.28318530718f / 60;
// 链路负责一次独占授权，返回已验证的完成正文长度。无完成帧时停止再授权。
struct Link {
    void *context;
    unsigned (*transfer)(void *, const uint8_t *, unsigned, Command, uint16_t, uint8_t *);
    volatile rt::Mail *mail = nullptr;
    int event = -1;
    bool (*signal)(void *, uint32_t) = nullptr;
};
struct Stamp {
    uint32_t received_us, sequence;
};
struct Feedback {
    uint8_t id;
    float position, velocity, voltage, target; // rad, rad/s, V, rad
    int16_t position_raw, speed_raw, load, current_raw, target_raw;
    uint8_t temperature, movement, status, queued;
    Stamp fast, speed_stamp, load_stamp, slow, current; // 每类独立更新，首次收到前为零
};
struct State {
    uint32_t sequence, granted_us;
    uint16_t written, updated, slow_updated, current_updated;
    Feedback items[maximum];
    float tick_us;
    imu::SixAxis axes;
    imu::Fusion fusion;
};
struct Goal {
    float position;
    uint16_t limit_raw;
    float speed; // Mode 0 限速 rad/s
    uint8_t acceleration;
};
enum class Update : uint8_t { none = 0, torque = 1, position = 2, goal = 6, ramp = 7 };
enum class Range : uint8_t { position = 2, speed = 4, load = 6, full = 15 };
struct Cycle {
    Range range = Range::load;
    Update update = Update::none;
    uint16_t write_mask = 0, slow_mask = 0, torque_mask = 0;
    bool current_only = false;
    Goal goals[maximum]{};
};
// 独立于上一次完整观测。只有收到对应完成帧后 transmitted 才有意义。
struct Outcome {
    uint16_t sequence, transmitted;
    uint8_t result, device_error;
    bool returned;
};
struct InfoData {
    uint8_t version, capacity;
    uint16_t max_reply;
    uint32_t baud;
};
struct Diagnostics {
    uint32_t now_us, completed, failures, axes, fusion;
};
class Hardware {
    Link link;
    unsigned count = 0;
    uint16_t seq = 0;
    uint8_t tx[max_request], rx[max_frame];
    State state_{};
    friend class Periodic;
    unsigned prepare(const Cycle &, uint8_t *) const;
    bool publish(const uint8_t *, unsigned);
    bool periodic = false;
    unsigned request(Command, const uint8_t *, unsigned);

  public:
    explicit Hardware(Link port) : link(port) {}
    bool init(const uint8_t *ids, unsigned n);
    bool info(InfoData &);
    bool health(Diagnostics &);
    bool exchange(const Cycle &cycle);
    bool torque(uint16_t mask, bool enable);
    bool limits(uint16_t mask, uint16_t limit_raw, float speed);
    bool mode(uint8_t id, uint8_t mode);
    bool read_imu();
    // 特殊寄存器事务。响应正文指针有效到下次调用。
    const uint8_t *access(Command op, const uint8_t *params, unsigned size, unsigned &response_size);
    // 单线程借用，下次 exchange、init 或 read_imu 会更新此对象。
    const State &latest() const { return state_; }
    Outcome outcome{};
    uint8_t result = 0, device_error = 0;
};
} // namespace pdb
