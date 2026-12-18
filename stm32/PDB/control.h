#pragma once
#include "servo.h"

namespace control {
enum class Event : uint8_t { none, feedback, written, enabled, disabled, error };
struct Counters {
    uint32_t reads, writes, errors, missed_reads, missed_writes;
};
const Counters &counters();

// 在空闲且卸力时配置，定时读取自动开始。所有 API 由同一前台调用。
bool init(const uint8_t *ids, unsigned count, unsigned read_hz, unsigned write_hz);
Event process(); // 每次最多解析一个包，返回 feedback 时可据此计算目标
void dispatch(); // 放在应用更新目标之后
bool pending();

// 以本次读到的位置建立保持目标，再开启扭矩。两参数为 Mode 0 原始限流、限速。
bool enable(uint16_t current, uint16_t speed);
bool enabled();
bool set_targets(const servo::Goal *targets); // 数量和顺序与 init 一致
void disable();
} // namespace control
