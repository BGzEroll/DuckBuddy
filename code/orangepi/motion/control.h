#pragma once

#include "rise.h"

namespace motion
{
    enum class phase : uint8_t
    {
        off,
        pickup,
        seated,
        prepare,
        rising,
        stand,
        walk,
        settle,
        approach,
        fold,
        land,
        park,
        parked,
        paused,
        fallen
    };
    enum class request : uint8_t
    {
        none,
        take,
        stand,
        move,
        stop,
        sit,
        rest,
        release_supported,
        abort,
        resume
    };
    struct command
    {
        request what = request::none;
        policy::twist velocity{};
        double seconds = 0;
    };

    struct control
    {
        policy::model &model;
        policy::feedback sensed{};
        phase state = phase::off;
        policy::pose target{};
        rise lift{};
        uint32_t stable = 0;
        bool accepted = false;
        explicit control(policy::model &model);
        int32_t tick(robot_session *session, const robot_sample &s, const command &cmd);
        const char *name() const;

      private:
        uint32_t elapsed = 0, blend = 0, recovering = 0, settle = 0, falling = 0, down = 0;
        uint64_t move_start = 0;
        double duration = 0;
        uint8_t neck_kp = 0;
        bool retracting = false;
        double trim = 0, neck = 0;
        policy::pose from{};
        policy::twist velocity{}, twist{};
        void enter(phase next);
        bool handle(const command &cmd, const robot_sample &s);
        bool fall(const robot_imu &imu);
        void plan(const robot_sample &s);
    };
} // namespace motion
