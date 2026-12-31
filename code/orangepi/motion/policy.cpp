#include "policy.h"
#include <algorithm>
#include <cmath>
#include <string>
#include <stdexcept>

namespace
{
    // r16 使用零位架坐标。观测和动作都跳过嘴，不改变躯干坐标系。
    constexpr uint32_t axis(uint32_t slot)
    {
        return slot + (slot >= 9);
    }
} // namespace

namespace policy
{
    /** 直接使用底层物理量。只在控制拍更新速度历史，不计接管复采。 */
    void feedback::update(const robot_sample &sample)
    {
        bool adjacent = finish_ns && sample.finish_ns - finish_ns <= 100000000;
        finish_ns = sample.finish_ns;
        volts = 0;
        for(uint32_t j = 0; j < robot_axes; j++)
        {
            const auto &a = sample.joints[j];
            position[j] = a.position;
            velocity[j] = adjacent ? last_velocity[j] : a.velocity;
            last_velocity[j] = a.velocity;
            current_ma[j] = std::abs(a.current_ma);
            volts += a.volts;
        }
        volts /= robot_axes;
        auto g = sample.imu.gravity, w = sample.imu.gyro;
        pitch = std::asin(std::clamp(g[0], -1., 1.)) / rad;
        roll = std::atan2(-g[1], -g[2]) / rad;
        speed = std::hypot(w[0], w[1], w[2]);
    }

    /** 在打开总线前装载并预热三个 r16 网络，复用固定大小的输入和输出。 */
    model::model(const char *folder)
    {
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(1);
        options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        auto cpu = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        const int64_t in_shape[] = {1, 61}, out_shape[] = {1, 14};
        input = Ort::Value::CreateTensor<float>(cpu, obs.data(), obs.size(), in_shape, 2);
        output = Ort::Value::CreateTensor<float>(cpu, previous.action.data(), previous.action.size(),
                                                 out_shape, 2);
        const char *names[] = {"hd1910_standup_clearance_13995.onnx", "hd1910_walk_m6_lateral_9497.onnx",
                               "hd1910_m6_sitstand_8997.onnx"};
        for(uint32_t i = 0; i < networks.size(); i++)
        {
            auto path = std::string(folder) + "/" + names[i];
            networks[i] = Ort::Session(env, path.c_str(), options);
            run(net(i));
        }
        previous = {};
    }

    void model::run(net which)
    {
        const char *in = "obs", *out = "actions";
        networks[uint32_t(which)].Run(Ort::RunOptions{nullptr}, &in, &input, 1, &out, &output, 1);
    }

    /** 构造 61 维观测，保留原始动作历史。头颈指令只输入网络，单位 rad。 */
    pose model::infer(net which, const robot_imu &imu, const feedback &s, const twist &cmd, double neck,
                      double scale)
    {
        std::copy_n(imu.gyro, 3, obs.begin());
        std::copy_n(imu.gravity, 3, obs.begin() + 3);
        for(uint32_t i = 0; i < 14; i++)
        {
            uint32_t j = axis(i);
            obs[6 + i] = s.position[j] - home[j];
            obs[20 + i] = s.velocity[j];
            obs[34 + i] = previous.action[i];
        }
        std::copy(cmd.begin(), cmd.end(), obs.begin() + 48);
        obs[51] = neck;
        // 52..60 的头部其余分量和躯干命令保持零。
        run(which);
        for(uint32_t i = 0; i < 14; i++)
        {
            uint32_t j = axis(i);
            double target = home[j] + scale * previous.action[i];
            if(!std::isfinite(target))
            {
                throw std::runtime_error("策略输出非有限值");
            }
            double alpha = j >= 5 && j <= 8 ? .5 : .7;
            previous.filtered[j] =
                previous.initialized ? alpha * target + (1 - alpha) * previous.filtered[j] : target;
        }
        previous.initialized = true;
        return previous.filtered;
    }

    /** 沿用训练坐标的动作范围，机械组合间隙和最终位置码交给底层。 */
    void limit(pose &q)
    {
        constexpr double range[][2] = {{-25, 30}, {-22, 22}, {-90, 90},   {-90, 90}, {-90, 90},
                                       {-90, 60}, {-90, 90}, {-170, 170}, {-25, 25}, {-5, 30},
                                       {-30, 25}, {-22, 22}, {-90, 90},   {-90, 90}, {-90, 90}};
        for(uint32_t i = 0; i < robot_axes; i++)
        {
            q[i] = std::clamp(q[i], range[i][0] * rad, range[i][1] * rad);
        }
    }
} // namespace policy
