#include "client.h"
#include "../code/orangepi/motion/policy.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <vector>
#include <sys/socket.h>

struct segment
{
    policy::twist velocity;
    uint32_t end;
};

/** 站稳后用 r16 处理站姿和连续速度指令。进程只有观测通道，结束后把控制交还给起落策略。 */
int main(int, char **argv)
{
    auto file = std::filesystem::path(argv[0]);
    std::vector<segment> route;
    if(file.filename() == "walk")
    {
        std::ifstream in(file.parent_path() / "route.txt");
        policy::twist v;
        double seconds, elapsed = 0;
        while(in >> v[0] >> v[1] >> v[2] >> seconds)
        {
            elapsed += seconds;
            route.push_back({v, static_cast<uint32_t>(std::lround(elapsed * 50))});
        }
        if(route.empty())
        {
            return 2;
        }
    }
    policy::model model(file.parent_path().c_str());
    policy::twist twist{};
    uint32_t moving = 0, settle = 0, quiet = 0;
    policy::feedback feedback{};
    policy::pose from{};
    uint32_t count = 0, recovering = 0;
    if(send(0, "ready", 5, MSG_NOSIGNAL) != 5)
    {
        return 1;
    }
    observation x{};
    while(recv(0, &x, sizeof x, 0) == sizeof x)
    {
        if(x.first)
        {
            count = 0;
            recovering = 50;
            twist = {};
            moving = settle = quiet = 0;
            feedback = {};
            std::copy_n(x.last, robot_axes, from.begin());
            model.previous.filtered = from;
            model.previous.initialized = true;
            for(uint32_t i = 0; i < 14; ++i)
            {
                uint32_t j = i + (i >= 9);
                model.previous.action[i] = from[j] - policy::home[j];
            }
        }
        feedback.update(x.sample);
        auto &imu = x.sample.imu;
        // 与正式站姿交接一致，首拍保留已发目标，再从原姿态混入网络输出。
        bool upright = imu.gravity[2] < -.94;
        // 复用原作者的指令平滑、速度模长选网及收步时间，整段保留原始动作历史。
        policy::twist requested{};
        if(!route.empty() && count >= 100)
        {
            while(moving < route.size() && count - 100 >= route[moving].end)
            {
                ++moving;
            }
            if(moving < route.size())
            {
                requested = route[moving].velocity;
            }
        }
        // 后退突然收步会放大髋膝摆动。只在后退松开时调整原指令平滑系数。
        double alpha = requested == policy::twist{} && twist[0] < 0 ? .055 : .2;
        for(uint32_t i = 0; i < 3; ++i)
        {
            twist[i] += alpha * (requested[i] - twist[i]);
        }
        bool walk = std::hypot(twist[0], twist[1], twist[2]) > .05;
        if(walk)
        {
            settle = 100;
        }
        else if(settle)
        {
            --settle;
            walk = true;
        }
        double scale = !walk && !recovering && upright ? .6 : 1.;
        auto target =
            model.infer(walk ? policy::net::walk : policy::net::stand, imu, feedback, twist, 0, scale);
        if(recovering)
        {
            recovering = upright ? recovering - 1 : 50;
        }
        double blend = std::min(1., count / 40.);
        for(uint32_t i = 0; i < robot_axes; ++i)
        {
            target[i] = from[i] + blend * (target[i] - from[i]);
        }
        policy::limit(target);
        result y{};
        std::copy(target.begin(), target.end(), y.goal);
        ++count;
        if(route.empty())
        {
            y.done = count == STAND_TICKS;
        }
        else
        {
            quiet = moving == route.size() && !walk && upright && feedback.speed < .15 ? quiet + 1 : 0;
            y.done = quiet >= 50;
        }
        if(send(0, &y, sizeof y, MSG_NOSIGNAL) != sizeof y)
        {
            return 1;
        }
    }
}
