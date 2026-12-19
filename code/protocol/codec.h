#pragma once
#include "gateway.h"

namespace pdb {
// CRC-16/CCITT-FALSE，按字节更新。
inline uint16_t crc16(uint16_t crc, uint8_t x) {
    uint16_t v = (crc >> 8) ^ x;
    v ^= v >> 4;
    return (crc << 8) ^ (v << 12) ^ (v << 5) ^ v;
}
inline unsigned encode(uint8_t *dst, Command cmd, uint16_t seq, const uint8_t *payload, unsigned size) {
    if (size > max_payload) return 0;
    // 帧外零字节吸收 HAT 换向时的起始沿偏移。
    dst[0] = 0;
    dst[1] = magic;
    dst[2] = request_tag;
    unsigned code = 1 + frame_header, n = code + 1;
    uint16_t crc = crc_init;
    auto add = [&](uint8_t v) {
        crc = crc16(crc, v);
        if (v != 255) dst[n++] = v;
        if (v == 255 || n - code == 255) {
            dst[code] = 255 - (n - code);
            code = n++;
        }
    };
    add(address);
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
    if (n < min_frame || n > max_frame || p[0] != magic || p[1] != reply_tag ||
        n != (p[2] | unsigned(p[3]) << 7))
        return 0;
    unsigned used = 0;
    uint16_t crc = crc_init;
    for (unsigned i = frame_header; i < n;) {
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
    return !crc && used >= reply::header + 2 && out[0] == address && out[1] == op &&
                   (out[2] | out[3] << 8) == seq
               ? used - 2
               : 0;
}
inline uint16_t written_mask(const uint8_t *p, unsigned n) {
    if (n < reply::exchange_header) return 0;
    return p[reply::written] | p[reply::written + 1] << 8;
}
} // namespace pdb
