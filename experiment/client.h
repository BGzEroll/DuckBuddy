#pragma once
#include "robot.h"

// 同一台主机的 SOCK_SEQPACKET，每次交接首拍显式同步。
struct observation
{
    robot_sample sample;
    double last[robot_axes];
    uint8_t first;
};

struct result
{
    double goal[robot_axes];
    uint8_t done;
};
