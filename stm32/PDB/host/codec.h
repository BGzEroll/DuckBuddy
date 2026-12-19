#pragma once
#include <stdint.h>

// 网关正文的 CRC-16/CCITT-FALSE。E902 和 ARM 使用相同的线格式。
namespace pdb {
constexpr unsigned max_frame = 1418, max_request = 288;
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
inline uint16_t crc16(uint16_t crc, uint8_t x) {
    uint16_t v = (crc >> 8) ^ x;
    v ^= v >> 4;
    return (crc << 8) ^ (v << 12) ^ (v << 5) ^ v;
}
inline unsigned encode(uint8_t *dst, Command cmd, uint16_t seq, const uint8_t *payload, unsigned size) {
    if (size > 270) return 0;
    // 帧外零字节吸收 HAT 换向时的起始沿偏移。
    dst[0] = 0;
    dst[1] = 0xd5;
    dst[2] = 0x51;
    unsigned code = 5, n = 6;
    uint16_t crc = 0xffff;
    auto add = [&](uint8_t v) {
        crc = crc16(crc, v);
        if (v != 255) dst[n++] = v;
        if (v == 255 || n - code == 255) {
            dst[code] = 255 - (n - code);
            code = n++;
        }
    };
    add(200);
    add(cmd);
    add(seq);
    add(seq >> 8);
    for (unsigned i = 0; i < size; ++i) add(payload[i]);
    uint16_t final = crc;
    add(final >> 8);
    add(final);
    dst[code] = 255 - (n - code);
    dst[3] = (n - 1) & 127;
    dst[4] = (n - 1) >> 7;
    return n;
}
inline unsigned decode(uint8_t *out, const uint8_t *p, unsigned n, Command op, uint16_t seq) {
    if (n < 26 || n > max_frame || p[0] != 0xd5 || p[1] != 0x52 || n != (p[2] | unsigned(p[3]) << 7))
        return 0;
    unsigned used = 0;
    uint16_t crc = 0xffff;
    for (unsigned i = 4; i < n;) {
        unsigned run = 255 - p[i++];
        if (!run || i + run - 1 > n) return 0;
        for (unsigned j = 1; j < run; ++j) {
            uint8_t b = p[i++];
            if (b == 255) return 0;
            out[used++] = b;
            crc = crc16(crc, b);
        }
        if (run < 255 && i < n) {
            out[used++] = 255;
            crc = crc16(crc, 255);
        }
    }
    return !crc && used >= 21 && out[0] == 200 && out[1] == op && (out[2] | out[3] << 8) == seq
               ? used - 2
               : 0;
}
} // namespace pdb
