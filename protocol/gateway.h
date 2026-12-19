#pragma once
#include <stdint.h>

namespace pdb {
constexpr unsigned maximum = 15;
constexpr unsigned max_request = 288, max_frame = 1418, max_payload = 270;
constexpr uint8_t address = 200, magic = 0xd5, request_tag = 0x51, reply_tag = 0x52;
constexpr uint16_t crc_poly = 0x1021, crc_init = 0xffff;
constexpr unsigned frame_header = 4, request_header = 4;
constexpr uint8_t include_imu = 1;

enum Command : uint8_t {
    Ping = 1,
    Read = 2,
    Write = 3,
    RegWrite = 4,
    Action = 5,
    Imu = 17,
    Configure = 18,
    Exchange = 32,
    Info = 33,
    Health = 34,
    SyncRead = 130,
    SyncWrite = 131
};

namespace result {
constexpr uint8_t ok = 0, invalid = 1, timeout = 3, echo = 4, line = 5, frame = 6,
                  checksum = 7, device = 8, powered = 9, verify = 10;
}

// 解码后的完成正文。下标不含帧头、COBS 和 CRC。
namespace reply {
constexpr unsigned status = 4, error = 5, granted = 6, sequence = 10, updated = 14;
constexpr unsigned count = 16, width = 17, flags = 18, header = 19;
constexpr unsigned written = header, slow = 21, slow_width = 23, exchange_header = 24;
}
constexpr unsigned min_frame = frame_header + reply::header + 2 + 1; // CRC 和 COBS 码

// INFO 按字段传输，不能直接复制含填充的本地结构体。
struct InfoData {
    uint8_t capacity;
    uint16_t max_reply;
    uint32_t baud;
};
constexpr unsigned info_size = 1 + 2 + 4;
struct Diagnostics {
    uint32_t now_us, completed, failures, axes, fusion;
};
static_assert(sizeof(Diagnostics) == 20);

// EXCHANGE 参数开头 7 字节，随后是 ID 列表和写入数据。
constexpr unsigned exchange_prefix = 7;
constexpr uint8_t current_flag = 0x10;
enum class Update : uint8_t { none = 0, torque = 1, position = 2, goal = 6, ramp = 7 };
enum class Range : uint8_t { position = 2, speed = 4, load = 6, full = 15 };
} // namespace pdb
