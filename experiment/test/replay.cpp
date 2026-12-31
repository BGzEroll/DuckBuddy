#include "../policy.h"
#include <algorithm>
#include <chrono>
#include <cstdio>

/** 仅读取标准输入的历史样本，用上一拍实际已发目标复算双向网络，不链接总线。 */
int main(int argc, char **argv)
{
    if(argc != 2)
    {
        return 1;
    }
    transfer net(argv[1]);
    cycle_record row{};
    if(fread(&row, sizeof row, 1, stdin) != 1)
    {
        return 1;
    }
    pose last{};
    do
    {
        std::copy_n(row.state.sent, robot_axes, last.begin());
        if(fread(&row, sizeof row, 1, stdin) != 1)
        {
            break;
        }
        for(bool up : {true, false})
        {
            auto start = std::chrono::steady_clock::now();
            net.plan(row.sample, last, up);
            auto elapsed = std::chrono::steady_clock::now() - start;
            double us = std::chrono::duration<double, std::micro>(elapsed).count();
            printf("%u %.3f", row.sample.tick, us);
            for(auto angle : net.target)
            {
                printf(" %.9g", angle);
            }
            puts("");
        }
    } while(true);
    return ferror(stdin);
}
