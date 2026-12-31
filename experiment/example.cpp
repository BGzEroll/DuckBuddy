#include "client.h"
#include <algorithm>
#include <sys/socket.h>
#include <unistd.h>

#ifndef VERSION
#define VERSION 1
#endif

/** 示例待测进程只接收观测和返回支撑目标，不链接总线库。 */
int main()
{
    if(send(0, "ready", 5, MSG_NOSIGNAL) != 5)
    {
        return 1;
    }
    observation x{};
    uint32_t count = 0;
    while(recv(0, &x, sizeof x, 0) == sizeof x)
    {
        if(x.first)
        {
            count = 0;
        }
#ifdef CRASH
        if(count == 5)
        {
            return 3;
        }
#endif
        result y{};
        std::copy_n(x.last, robot_axes, y.goal);
        y.done = ++count == 25 * VERSION;
        if(send(0, &y, sizeof y, MSG_NOSIGNAL) != sizeof y)
        {
            return 1;
        }
    }
}
