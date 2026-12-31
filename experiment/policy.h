#pragma once
#include "robot.h"
#include <onnxruntime_cxx_api.h>
#include <array>

constexpr uint16_t active = 0x7dff;
constexpr double degree = 3.14159265358979323846 / 180;
using pose = std::array<double, robot_axes>;

struct transfer
{
    explicit transfer(const char *path);
    pose plan(const robot_sample &sample, const pose &last, bool stand);
    std::array<float, 33> obs{};
    std::array<float, 14> target{};

  private:
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "transfer"};
    Ort::Session session{nullptr};
    Ort::Value input{nullptr}, output{nullptr};
    void infer();
};

struct cycle_record
{
    robot_sample sample;
    robot_status state;
    uint64_t end;
    int32_t result;
    uint32_t control, steady, completed;
};
static_assert(sizeof(cycle_record) == 1136);
