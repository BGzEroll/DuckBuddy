#include "policy.h"
#include <algorithm>
#include <cmath>

/** 提前加载双向策略并预热。整个控制周期复用同一对张量。 */
transfer::transfer(const char *path)
{
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    session = Ort::Session(env, path, options);
    auto cpu = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const int64_t in[] = {1, 33}, out[] = {1, 14};
    input = Ort::Value::CreateTensor<float>(cpu, obs.data(), obs.size(), in, 2);
    output = Ort::Value::CreateTensor<float>(cpu, target.data(), target.size(), out, 2);
    infer();
}

void transfer::infer()
{
    const char *in = "obs", *out = "target";
    session.Run(Ort::RunOptions{nullptr}, &in, &input, 1, &out, &output, 1);
}

/** 只依赖本拍反馈和已发位置码，暂停及交回时无额外的隐状态需重置。 */
pose transfer::plan(const robot_sample &s, const pose &last, bool stand)
{
    auto g = s.imu.gravity;
    for(uint32_t i = 0; i < 14; i++)
    {
        uint32_t j = i + (i >= 9);
        obs[i] = last[j] / degree;
        obs[i + 14] = s.joints[j].position / degree;
    }
    obs[28] = std::asin(std::clamp(g[0], -1., 1.)) / degree;
    obs[29] = std::atan2(-g[1], -g[2]) / degree;
    obs[30] = s.imu.gyro[1] / degree;
    obs[31] = s.imu.gyro[0] / degree;
    obs[32] = stand ? 1 : -1;
    infer();
    pose result{};
    for(uint32_t i = 0; i < 14; i++)
    {
        result[i + (i >= 9)] = target[i] * degree;
    }
    result[9] = s.joints[9].position;
    return result;
}
