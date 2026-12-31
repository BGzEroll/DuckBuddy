#include "client.h"
#include "../code/orangepi/motion/policy.h"
#include <algorithm>
#include <filesystem>
#include <sys/socket.h>

/** 站稳后由正式 r16 站姿网络接管。进程只有观测通道，结束后把控制交还给起落策略。 */
int main(int, char **argv)
{
    policy::model model(std::filesystem::path(argv[0]).parent_path().c_str());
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
        double scale = !recovering && upright ? .6 : 1.;
        auto target = model.infer(policy::net::stand, imu, feedback, {}, 0, scale);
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
        y.done = ++count == STAND_TICKS;
        if(send(0, &y, sizeof y, MSG_NOSIGNAL) != sizeof y)
        {
            return 1;
        }
    }
}
