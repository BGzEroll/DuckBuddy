#pragma once
#include "policy.h"
#include <cmath>

namespace motion
{
    struct rise
    {
        enum class phase : uint8_t
        {
            left,
            right,
            extend
        };
        phase stage = phase::left;
        double fraction = 0;
        uint32_t idle = 0;
        bool step(const policy::feedback &s, const robot_imu &imu, policy::pose &target);

      private:
        double correction = 0;
        double best[2] = {INFINITY, INFINITY};
        bool advance(double foot, double other);
    };
} // namespace motion
