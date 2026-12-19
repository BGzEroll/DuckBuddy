#pragma once
#include "../protocol/gateway.h"

namespace servo {
constexpr unsigned max_count = pdb::maximum;
constexpr unsigned feedback_size = 15;
constexpr uint8_t broadcast = 0xfe;

enum class Result : uint8_t {
    idle,
    busy,
    ok,
    timeout = pdb::result::timeout,
    echo = pdb::result::echo,
    line = pdb::result::line,
    frame = pdb::result::frame,
    checksum = pdb::result::checksum,
    device = pdb::result::device,
    powered = pdb::result::powered,
    verify = pdb::result::verify
};
struct Reply {
    Result result;
    uint8_t error;
    const uint8_t *data;
};

// 前台单事务。成功提交返回 true，process() 消费硬件完成事件，reply() 保留到下次提交。
bool pending();
void process();
unsigned consumed();
bool busy();
const Reply &reply();
bool ping(uint8_t id);
bool read(uint8_t id, uint8_t address, uint8_t length);
bool write(uint8_t id, uint8_t address, const uint8_t *data, uint8_t length, bool ack = true);
bool reg_write(uint8_t id, uint8_t address, const uint8_t *data, unsigned length, bool ack = true);
bool action(uint8_t id = broadcast, bool ack = true);
bool sync_read_regs(const uint8_t *ids, unsigned count, uint8_t address, unsigned length);
// entries 依次为 ID、length 字节数据，重复 count 次。
bool sync_write_regs(uint8_t address, unsigned length, const uint8_t *entries, unsigned count);
const uint8_t *raw(unsigned index); // 从包头开始，仅对已收齐的包有效，直到下一次提交
uint32_t received_us(unsigned index);
uint32_t feedback_sequence(); // 地址 56 起完整 15 字节同步读的成功组数

// 单台配置。先读扭矩开关，只允许在卸力时写 EEPROM，最后回读设置和锁。
bool set_id(uint8_t id, uint8_t new_id);
bool set_level(uint8_t id, uint8_t level);
bool set_mode(uint8_t id, uint8_t mode);
} // namespace servo
