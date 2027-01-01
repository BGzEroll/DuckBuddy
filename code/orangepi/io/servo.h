#pragma once
#include "bus.h"
#include "robot.h"

namespace servo
{
    constexpr uint32_t count = robot_axes;
    extern const uint8_t ids[count];
    enum instruction : uint8_t
    {
        read_op = 2,
        write_op = 3,
        sync_read_op = 0x82,
        sync_write_op = 0x83
    };
    enum
    {
        bad_frame = -1,
        bad_checksum = -2
    };
    int32_t parse(const uint8_t *r, uint32_t n, uint32_t id, uint32_t width);

    struct frame
    {
        uint8_t bytes[260]{0, 255, 255};
        uint32_t size = 0;
        bool read(uint8_t id, uint8_t address, uint8_t n);
        bool write(uint8_t id, uint8_t address, const uint8_t *data, uint32_t n);
        bool sync_read(const uint8_t *ids, uint32_t n, uint32_t address, uint32_t width);
        bool sync_write(const uint8_t *ids, uint32_t n, uint32_t address, uint32_t width,
                        const uint8_t *data);
        bool goals(const uint8_t *ids, uint32_t n, const uint16_t *positions);

      private:
        bool build(uint8_t id, instruction op, uint32_t n);
    };

    struct drive
    {
        bus::port &link;
        robot_status &state;
        bool inspect();
        bool sample(robot_sample &s);
        bool feedback(const robot_sample &s) const;
        bool capture_allowed(const robot_sample &s, uint16_t added, bool lift) const;
        bool compatible = false;
        uint32_t received_us = 0;

      private:
        friend struct ::robot_session;
        bool ram(uint16_t mask, uint8_t addr, uint8_t width, const uint8_t *values);
        bool gain(uint16_t mask, const uint8_t *kp);
        bool release(uint16_t mask);
        bool arm(uint16_t mask, const robot_sample &s, uint32_t tick, double neck_target);
        bool goals(uint16_t mask, const double *q, uint32_t tick);
    };
    bool transition(const double *target, const robot_joint *j, uint16_t mask, double *q,
                    const double *previous = nullptr);
    double neck_minimum();
    bool in_range(const double *q, uint16_t mask);
} // namespace servo
