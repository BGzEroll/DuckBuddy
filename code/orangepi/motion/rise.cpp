#include "rise.h"
#include <algorithm>

namespace
{
    using std::clamp;
    using std::max;
    using std::min;
    using reference = std::array<double, 10>;
    // 本机 M6 分步起立拟合。左右腿各四个角（侧摆、髋、膝、踝），末两项为颈和点头，单位度。
    constexpr reference start = {2, -26, 68, 6, 2, -26, 68, 6, 12, 19};
    constexpr reference knots[] = {
        {11.6769228, -37.6965604, 54.1574525, 46.491444, 4.4717936, -42.3094332, 70.4504819, 1.5171484,
         -4.4368452, 29.580772},
        {-9.1584006, 14.1711864, 69.2972475, 66.1163632, 13.4244576, -42.6285296, 60.4360545, 9.1690373,
         32.215038, 6.2725984},
        {-12.4407959, 12.6140628, 68.1862697, 76.179461, 8.0388696, -48.9737328, 61.9882474, 50.4818148,
         -18.9284276, 9.2034516},
        {-12.2722812, 20.4525844, 64.3881957, 69.615129, -7.4608259, 18.822992, 55.111743, 58.307377,
         -1.2931332, 14.8847184},
        {-6.1290357, -6.1327861, 19.81641, 46.8962899, -8.6826622, -11.9383304, 19.9742098, 49.7431145,
         11.0176774, 12.1470829},
        {-1.2206498, -24.7958302, -5.1659868, 28.6633521, -5.1359188, -28.8315113, -3.6446797, 26.9689038,
         18.9485005, 16.8848672},
    };
    double smooth(double t)
    {
        t = clamp(t, 0., 1.);
        return t * t * (3 - 2 * t);
    }

    double transfer(reference &z, uint32_t stage, double t)
    {
        double a = smooth(t * 2), b = smooth(t * 2 - 1);
        auto &mid = knots[stage * 2];
        auto &end = knots[stage * 2 + 1];
        for(uint32_t j = 0; j < z.size(); ++j)
        {
            z[j] += a * (mid[j] - z[j]) + b * (end[j] - mid[j]);
        }
        return a;
    }

    void first(reference &z, double t, double p, double r, double left)
    {
        transfer(z, 0, t);
        double e = p - 10. * t;
        double side = r - 10. * t;
        double foot = left + 90. * (1. - t);
        z[1] += 2.3315277 * e - 0.0331995 * side;
        z[5] += 1.8916745 * e + 2.344892 * side;
        z[8] += 1.7275555 * e;
        z[0] += 0.5800182 * side;
        z[4] += -1.5756148 * side;
        z[3] += 0.3759452 * e - 1.0715378 * foot;
        z[2] += 0.6382117 * foot;
        z[6] += -1.274823 * e;
    }
    void second(reference &z, double t, double p, double r, double left, double right, double dp)
    {
        double a = transfer(z, 1, t);
        double e = p - 9.;
        double side = r - 10. * (1. - t);
        double foot = right + 90. * (1. - t);
        z[1] += a * (0.260324 * e + 0.9697074 * side);
        z[5] += a * (0.009131 * e - 0.0027068 * side);
        z[8] += a * 0.1277087 * e;
        z[0] += a * -0.7666852 * side;
        z[4] += a * -0.2311389 * side;
        z[3] += a * (-0.0875296 * e + 0.2374184 * left);
        z[2] += a * -0.1842909 * left;
        z[6] += a * 0.0409205 * foot;
        z[7] += a * -0.2826088 * foot;

        double u = smooth((t - 0.46) / 0.24);
        double v = smooth((t - 0.70) / 0.30);
        double mid = u - v;
        double pitch = p - 1. + 0.013 * dp;
        double roll = r - 9. * (1. - t);
        z[1] += u * (-0.21749 * left - 0.199595 * pitch + 0.145713 * roll) + 1.363427 * mid + 3.309807 * v;
        z[2] += u * 0.080482 * left + 4.656209 * v;
        z[3] += u * (0.164269 * left - 0.166403 * pitch) - 1.247569 * v;
        z[5] += v * (0.269629 * left - 0.13429 * pitch + 0.091213 * roll) + 10.082789 * mid + 2.090185 * v;
        z[6] += v * (0.119955 * pitch - 2.56582);
        z[7] += v * (0.362795 * left + 0.600198 * pitch - 1.391842);
        z[8] += u * (0.187928 * pitch - 0.459242 * left) - 8.291072 * mid - 2.296087 * v;
        z[0] += u * 0.62742 * roll + 2.769243 * v;
        z[4] += u * -0.496109 * roll - 2.088398 * v;
    }
    void extend(reference &z, double t, double p, double r, double left, double right)
    {
        double a = transfer(z, 2, t);
        double e = p - 3.;
        for(uint32_t i : {0u, 4u})
        {
            double side = i ? -r : r, foot = i ? right : left;
            z[i] += a * 0.2082437 * side;
            z[i + 1] += a * (0.9246038 * e - 1.7661743 * side - 0.6925377 * foot);
            z[i + 2] += a * (0.9854261 * e + 3.4553668 * side - 2.1169169 * foot);
            z[i + 3] += a * (2.6276288 * e - 0.8127463 * side - 1.0619781 * foot);
        }
        z[8] += a * 0.5913466 * e;
        z[9] += a * -0.7655777 * e;
    }

} // namespace
namespace motion
{
    // 参考走到末端才统计停滞。按两项门槛分别记录最小差距。
    bool rise::advance(double foot, double other)
    {
        if(fraction < 1)
        {
            return false;
        }
        if(foot < 0 && other < 0)
        {
            fraction = 0;
            idle = 0;
            best[0] = best[1] = INFINITY;
            return true;
        }
        double &prior = best[foot < 0];
        double gap = foot >= 0 ? foot : other;
        if(gap <= prior - 1)
        {
            prior = gap;
            idle = 0;
        }
        ++idle;
        return false;
    }

    /** 左脚先落、右脚跟进，双足和机身速率达标后按膝角伸展。返回是否可以交给站立网络。 */
    bool rise::step(const policy::feedback &s, const robot_imu &imu, policy::pose &target)
    {
        using policy::rad;
        const auto &q = s.position;
        double p = s.pitch, r = s.roll, dp = imu.gyro[1] / rad, dr = imu.gyro[0] / rad;
        double left = p + (q[2] - q[3] + q[4]) / rad, right = p + (-q[12] + q[13] - q[14]) / rad;
        auto z = start;
        // 后一段从前一段当拍的反馈结果起步。
        first(z, stage == phase::left ? fraction : 1., p + .08 * dp, r + .07 * dr, left);
        if(stage == phase::left)
        {
            if(advance(max(-7 - left, left - 8), right + 60))
            {
                stage = phase::right;
            }
            else
            {
                fraction = min(1., fraction + clamp(1 + .01 * (left + 90 * (1 - fraction)), .6, 1.2) / 48);
            }
        }
        if(stage != phase::left)
        {
            second(z, stage == phase::right ? fraction : 1., p + .07 * dp, r + .07 * dr, left, right, dp);
            if(stage == phase::right)
            {
                // 右脚转平前抑制实测过早前倾。
                if(right > -37.5 && right < -28)
                {
                    correction = max(correction, min(14., 7 * (p + .10 * dp + 7.5)));
                }
                if(right < -20)
                {
                    // 左脚仍明显前倾时，提前回收颈部。与原俯仰修正取大，不叠加幅度。
                    double lead = clamp(4 * (left - 6), 0., 14.);
                    z[8] += max(lead, correction);
                }
                if(advance(std::hypot(left, right) - 11, max(std::abs(dp), std::abs(dr)) - 54))
                {
                    stage = phase::extend;
                }
                else
                {
                    fraction =
                        min(1., fraction + clamp(1 + .009 * (right + 90 * (1 - fraction)), .6, 1.2) / 28);
                }
            }
        }
        if(stage == phase::extend)
        {
            extend(z, fraction, p + .10 * dp, r + .08 * dr, left, right);
            double knee = (q[3] - q[13]) * .5 / rad;
            fraction = min(1., fraction + clamp(1 + .01 * (66 * (1 - fraction) - knee), .6, 1.2) / 64);
        }
        target = {};
        for(uint32_t i : {0u, 4u})
        {
            z[i] = clamp(z[i], -13., 14.);
            z[i + 1] = clamp(z[i + 1], -70., 20.);
            z[i + 3] = clamp(z[i + 3], -15., 67.);
            for(uint32_t j = 0; j < 4; ++j)
            {
                target[(i ? 11 : 1) + j] = (i ? -rad : rad) * z[i + j];
            }
        }
        target[5] = clamp(z[8], -48., 38.) * rad;
        target[6] = clamp(z[9], max(target[5] / rad - 20., -15.), 46.) * rad;
        return stage == phase::extend && fraction == 1;
    }
} // namespace motion
