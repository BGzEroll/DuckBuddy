#pragma once
#include <stdint.h>

namespace servo {
constexpr unsigned max_count = 15;
constexpr unsigned feedback_size = 15;
constexpr uint8_t broadcast = 0xfe;

struct Feedback {
    uint32_t received_us;                      // 本包最后字节的 RX DMA TC 中断入口
    float position, velocity, target, voltage; // rad, rad/s, rad, V
    int16_t load;                              // 原始有向 PWM 计数
    uint8_t temperature, movement, status, id;
    int16_t position_raw, speed_raw, current_raw;
};
struct Group {
    Feedback items[max_count];
    uint32_t sequence, received_us;
    int16_t target_raw[max_count]; // 地址 67，顺序同 items
    uint16_t updated;              // 位 i 对应本次请求第 i 个设备
    uint8_t count;
};
struct Goal {
    uint16_t position, current, speed; // Mode 0，编码器绝对位置、限流、限速计数
};
Goal goal(float radians, uint16_t limit_raw, float speed_rad_s);

enum class Result : uint8_t {
    idle,
    busy,
    ok,
    timeout,
    echo,
    line,
    frame,
    checksum,
    device,
    powered,
    verify
};
struct Reply {
    Result result;
    uint8_t id, error, length;
    const uint8_t *data;
    uint32_t received_us;
};

// 前台单事务。成功提交返回 true，process() 消费硬件完成事件，reply() 保留到下次提交。
void init(uint32_t baud = 1000000);
bool pending();
void process();
unsigned consumed();
bool busy();
const Reply &reply();
bool probe(uint32_t baud); // 仅接一台时，指定本机波特率并广播 Ping，返回值在 reply().id
bool ping(uint8_t id);
bool read(uint8_t id, uint8_t address, uint8_t length);
bool write(uint8_t id, uint8_t address, const uint8_t *data, uint8_t length, bool ack = true);
bool reg_write(uint8_t id, uint8_t address, const uint8_t *data, unsigned length, bool ack = true);
bool action(uint8_t id = broadcast, bool ack = true);
bool sync_read_regs(const uint8_t *ids, unsigned count, uint8_t address, unsigned length);
// entries 依次为 ID、length 字节数据，重复 count 次。
bool sync_write_regs(uint8_t address, unsigned length, const uint8_t *entries, unsigned count);
const uint8_t *raw(unsigned index); // 上次成功读的第 i 段，下一次提交前有效
uint32_t received_us(unsigned index);
bool feedback(uint8_t id);
bool sync_read(const uint8_t *ids, unsigned count);
// 仅在反馈事务成功后由前台读取，按请求顺序，下次反馈完成前有效。
const Feedback &sample(unsigned index = 0);
const Group *group();                     // 最近一次全部校验通过的组
const Feedback *incoming(unsigned index); // 正在接收的本组，未完成此包时返回空
bool prepare_write(const uint8_t *ids, const Goal *targets, unsigned count);
bool send_prepared();
bool sync_torque(const uint8_t *ids, unsigned count, bool on);
bool set_goal(uint8_t id, Goal target);
bool sync_write(const uint8_t *ids, const Goal *targets, unsigned count);
bool torque(uint8_t id, bool on);

// 单台配置。先读扭矩开关，只允许在卸力时写 EEPROM，最后回读设置和锁。
bool set_id(uint8_t id, uint8_t new_id);
bool set_baud(uint8_t id, uint8_t baud_code);
bool set_level(uint8_t id, uint8_t level);
bool set_mode(uint8_t id, uint8_t mode);
#if PROFILE
struct Profile {
    uint32_t transactions, parse_cycles, parse_peak, echoes, end, published;
};
extern Profile profile;
struct StreamMetrics {
    uint32_t slices, overlapped, first_done;
};
extern StreamMetrics streaming;
#endif
} // namespace servo
