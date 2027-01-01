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
        // 包括接管时重新读取的中间帧，只有控制拍才更新躯干姿态。
        if(initialized &&
           (int32_t(raw.snapshot_us - snapshot_us) <= 0 || a.ticks <= ticks[0] || f.ticks <= ticks[1] ||
            int32_t(a.sequence - sequence[0]) <= 0 || int32_t(f.sequence - sequence[1]) <= 0))
        {
            return false;
        }
        initialized = true;
        s.tick_us = tick_us;
        s.snapshot_us = snapshot_us = raw.snapshot_us;
        s.ticks[0] = ticks[0] = a.ticks;
        s.ticks[1] = ticks[1] = f.ticks;
        s.published_us[0] = a.published_us;
        s.published_us[1] = f.published_us;
        s.sequence[0] = sequence[0] = a.sequence;
        s.sequence[1] = sequence[1] = f.sequence;
        copy(s.raw_accel, a.accel);
        copy(s.raw_gyro, a.gyro);
        copy(s.bias, f.bias);
        s.raw_q[0] = f.q.w;
        s.raw_q[1] = f.q.x;
        s.raw_q[2] = f.q.y;
        s.raw_q[3] = f.q.z;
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
        mount(s.accel, {s.raw_accel[0], s.raw_accel[1], s.raw_accel[2]});
        const auto &q = s.raw_q;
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
