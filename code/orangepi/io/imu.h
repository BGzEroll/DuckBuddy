#pragma once
#include "robot.h"
#include "../../protocol/snapshot.h"
#include <array>
namespace imu
{

    struct attitude
    {
        float tick_us;
        uint32_t samples = 0;
        bool accept(const direct::imu_sample &raw, robot_imu &s);
        bool update(robot_imu &s);

      private:
        uint64_t ticks[2]{};
        uint32_t sequence[2]{}, snapshot_us = 0;
        bool initialized = false;
    };
} // namespace imu
