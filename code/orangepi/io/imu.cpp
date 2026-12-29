#include "imu.h"
#include <algorithm>
#include <cmath>

namespace
{
    using vector3 = std::array<double, 3>;
    vector3 cross(const vector3 &u, const vector3 &v)
    {
        return {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    }
    double dot(const vector3 &a, const vector3 &b)
    {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }
    void normalize(vector3 &v)
    {
        double length = std::sqrt(dot(v, v));
        for(double &x : v)
        {
            x /= length;
        }
    }
    void copy(float *p, imu::vec3 v)
    {
        p[0] = v.x;
        p[1] = v.y;
        p[2] = v.z;
    }
    void mount(double *out, const vector3 &v)
    {
        out[0] = v[1];
        out[1] = v[0];
        out[2] = -v[2];
    }
} // namespace
namespace imu
{
    /** 保留传感器系原值与两路独立时钟，时间戳按无符号差展开。 */
    bool attitude::accept(const direct::imu_sample &raw, robot_imu &s)
    {
        const auto &a = raw.a;
        const auto &f = raw.f;
        // 包括接管时重新读取的中间帧，只有控制拍才更新姿态积分。
        if(initialized &&
           (int32_t(raw.snapshot_us - snapshot_us) <= 0 || a.ticks <= ticks[0] || f.ticks <= ticks[1] ||
            int32_t(a.sequence - sequence[0]) <= 0 || int32_t(f.sequence - sequence[1]) <= 0))
        {
            return false;
        }
        initialized = true;
        s.tick_us = raw.tick_us;
        s.snapshot_us = snapshot_us = raw.snapshot_us;
        s.ticks[0] = ticks[0] = a.ticks;
        s.ticks[1] = ticks[1] = f.ticks;
        s.published_us[0] = a.published_us;
        s.published_us[1] = f.published_us;
        s.sequence[0] = sequence[0] = a.sequence;
        s.sequence[1] = sequence[1] = f.sequence;
        s.dt_s[0] = a.dt_s;
        s.dt_s[1] = f.dt_s;
        copy(s.raw_accel, a.accel);
        copy(s.raw_gyro, a.gyro);
        copy(s.raw_gravity, f.gravity);
        copy(s.bias, f.bias);
        s.raw_q[0] = f.q.w;
        s.raw_q[1] = f.q.x;
        s.raw_q[2] = f.q.y;
        s.raw_q[3] = f.q.z;
        return true;
    }

    bool attitude::correct(robot_imu &s, const vector3 &rate, float *q)
    {
        // 仅用于六面记录对应的这块 PDB，按传感器 XYZ 排列。
        constexpr vector3 bias = {0.4009535, 0.763158, 5.8482515},
                          gain = {0.99002427, 0.98975053, 0.99059715};
        vector3 a;
        for(uint32_t i = 0; i < 3; i++)
        {
            a[i] = (s.raw_accel[i] - bias[i]) / gain[i];
        }
        mount(s.accel, a);
        double magnitude = std::sqrt(dot(a, a));
        double dt = (s.published_us[0] - previous_us) * 1e-6;
        bool near_g = std::abs(magnitude - 9.80665) < 1.3;
        vector3 v;
        if(samples && dt > 0 && dt < 0.1)
        {
            vector3 step;
            for(uint32_t i = 0; i < 3; ++i)
            {
                step[i] = -0.5 * dt * (prior[i] + rate[i]);
            }
            auto d = cross(step, up), d2 = cross(step, d);
            double weight = near_g ? dt / (0.6 + dt) : 0;
            for(uint32_t i = 0; i < 3; i++)
            {
                double p = up[i] + d[i] + 0.5 * d2[i];
                v[i] = near_g ? p + weight * (a[i] / magnitude - p) : p;
            }
            normalize(v);
        }
        else if(near_g)
        {
            for(uint32_t i = 0; i < 3; i++)
            {
                v[i] = a[i] / magnitude;
            }
        }
        else
        {
            return false;
        }
        // 沿用原算法的 binary32 归一化和回写，增量在双精度中计算。
        float length = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        double w = q[0] / length, x = q[1] / length, y = q[2] / length, z = q[3] / length;
        vector3 raw = {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
        double scalar = 1 + dot(v, raw);
        auto u = cross(v, raw);
        double norm = std::sqrt(scalar * scalar + dot(u, u));
        if(!std::isfinite(norm) || norm <= 1e-6)
        {
            return false;
        }
        auto [i, j, k] = u;
        q[0] = (w * scalar - x * i - y * j - z * k) / norm;
        q[1] = (w * i + x * scalar + y * k - z * j) / norm;
        q[2] = (w * j - x * k + y * scalar + z * i) / norm;
        q[3] = (w * k + x * j - y * i + z * scalar) / norm;
        previous_us = s.published_us[0];
        up = v;
        prior = rate;
        return true;
    }

    /** 扣除一次芯片零偏，将姿态和向量转换到躯干系 y,x,-z。 */
    bool attitude::update(robot_imu &s)
    {
        vector3 rate;
        for(uint32_t i = 0; i < 3; i++)
        {
            rate[i] = s.raw_gyro[i] - s.bias[i];
            if(!std::isfinite(rate[i]))
            {
                return false;
            }
        }
        mount(s.gyro, rate);
        float q[4];
        std::copy_n(s.raw_q, 4, q);
        if(six_face)
        {
            if(!correct(s, rate, q))
            {
                return false;
            }
        }
        else
        {
            mount(s.accel, {s.raw_accel[0], s.raw_accel[1], s.raw_accel[2]});
        }
        double n = 0;
        for(double a : q)
        {
            n += a * a;
        }
        n = std::sqrt(n);
        if(!(n >= 0.98 && n <= 1.02))
        {
            return false;
        }
        // q_sensor→world 右乘安装旋转的逆，保留原分量顺序与符号。
        double w = q[0] / n, x = q[1] / n, y = q[2] / n, z = q[3] / n;
        const double mx = -2 / (std::sqrt(2.0) * 2), my = -0.25 * (std::sqrt(2.0) * 2);
        s.q[0] = -x * mx - y * my;
        s.q[1] = w * mx - z * my;
        s.q[2] = w * my + z * mx;
        s.q[3] = x * my - y * mx;
        // 反向投影世界系向下单位向量，区别于芯片比力。
        vector3 axis = {s.q[1], s.q[2], s.q[3]};
        vector3 t = {-2 * axis[1], 2 * axis[0], 0};
        auto g = cross(axis, t);
        for(uint32_t i = 0; i < 3; i++)
        {
            g[i] = (i == 2 ? -1. : 0.) - s.q[0] * t[i] + g[i];
        }
        normalize(g);
        std::copy_n(g.data(), 3, s.gravity);
        if(samples < 25)
        {
            ++samples;
        }
        return true;
    }
} // namespace imu
