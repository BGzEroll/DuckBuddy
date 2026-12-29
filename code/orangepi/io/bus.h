#pragma once
#include <stdint.h>
#include "../../protocol/packet.h"
#include "../../protocol/snapshot.h"
namespace servo
{
    struct frame;
    struct drive;
} // namespace servo
struct robot_session;
namespace bus
{
    uint64_t now();

    struct port
    {
        port() = default;
        port(const port &) = delete;
        port &operator=(const port &) = delete;
        int fd = -1, mark = -1;
        bool blocked = false;
        uint16_t sequence = 0;
        uint64_t before[8]{}, finish = 0;
        uint32_t requests = 0, timeouts = 0, checksum_errors = 0, frame_errors = 0, device_errors = 0;
        uint8_t rx[512]{};
        uint32_t got = 0;
        ~port();
        bool open_port();
        bool ping(uint8_t id);
        int device_error = 0;
        uint32_t recoveries = 0;
        uint16_t missing = 0;
        bool recover_read();
        bool call(uint32_t op, void *out, uint32_t n, const void *in = nullptr, uint32_t size = 0);
        bool read(const uint8_t *ids, uint32_t num, uint32_t addr, uint32_t width, uint8_t *out);
        bool inventory(const uint8_t *ids, uint8_t *regs);
        bool snapshot(direct::imu_sample &s);
        bool stats(uint64_t *data);

      private:
        friend struct servo::drive;
        friend struct ::robot_session;
        bool enable_motion();
        bool send(const servo::frame &request_frame);
        bool exchange(const uint8_t *tx, uint32_t n, uint32_t expected, uint32_t timeout_ms, bool is_read);
        bool complete();
        bool motion = false;
        bool timed_out = false, read_only = false;
        bool failure(const char *reason);
        bool timeout();
        int parse_servo(const uint8_t *data, uint32_t id, uint32_t width);
    };
    bool healthy(const direct::imu_sample &s);
} // namespace bus
