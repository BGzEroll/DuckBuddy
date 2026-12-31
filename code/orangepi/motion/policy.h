#pragma once

#include "../io/robot.h"
#include <array>
#include <onnxruntime_cxx_api.h>

namespace policy
{
    using pose = std::array<double, robot_axes>;
    using twist = std::array<double, 3>;
    constexpr uint16_t active = robot_all ^ (1u << 9);
    constexpr double rad = 3.14159265358979323846 / 180;
    constexpr pose home = {0, -.0873, -.4579, -.0049, .4530, .3491, .3491, 0,
                           0, 0,      0,      .0873,  .4579, .0049, -.4530};

    enum class net : uint8_t
    {
        stand,
        walk,
        sit
    };

    struct feedback
    {
        pose position{}, velocity{}, current_ma{};
        double pitch, roll, speed, volts;
        void update(const robot_sample &sample);

      private:
        pose last_velocity{};
        uint64_t finish_ns = 0;
    };

    struct history
    {
        std::array<float, 14> action{};
        pose filtered{};
        bool initialized = false;
    };

    struct model
    {
        explicit model(const char *folder);
        pose infer(net which, const robot_imu &imu, const feedback &s, const twist &cmd, double neck,
                   double scale);
        history previous{};
        std::array<float, 61> obs{};

      private:
        Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "duck"};
        std::array<Ort::Session, 3> networks{Ort::Session(nullptr), Ort::Session(nullptr),
                                             Ort::Session(nullptr)};
        Ort::Value input{nullptr}, output{nullptr};
        void run(net which);
    };
    void limit(pose &q);
} // namespace policy
