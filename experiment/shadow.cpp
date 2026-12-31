#include "policy.h"
#include "servo.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

/** 独立只读入口，交替验证两个方向的单步推理，不把预测当作板端已发目标。 */
int main(int argc, char **argv)
{
    if(argc != 2)
    {
        return 1;
    }
    transfer model(argv[1]);
    auto s = robot_init(1);
    if(!s)
    {
        return 2;
    }
    int32_t rc = 0;
    for(uint32_t k = 0; k < 1000; k++)
    {
        robot_sample sample;
        if((rc = robot_read(s, &sample)) != robot_ok)
        {
            break;
        }
        pose last{}, bounded{};
        for(uint32_t j = 0; j < robot_axes; j++)
        {
            last[j] = sample.joints[j].position;
        }
        auto y = model.plan(sample, last, k % 2);
        bool ok = servo::transition(y.data(), sample.joints, active, bounded.data(),
                                    last[5] < -65 * degree ? last.data() : nullptr);
        auto end = bus::now();
        printf("%u %lu %lu %lu %lu %u %u %u", sample.tick, sample.start_ns, sample.servo_ns, sample.finish_ns,
               end, ok, sample.imu.sequence[0], sample.imu.sequence[1]);
        for(auto v : model.obs)
        {
            printf(" %.9g", v);
        }
        for(auto v : model.target)
        {
            printf(" %.9g", v);
        }
        puts("");
    }
    robot_status status{};
    robot_get_status(s, &status);
    int32_t closed = robot_shutdown(s);
    fprintf(stderr, "read=%d close=%d requests=%u motion=%u sent=%u errors=%u\n", rc, closed, status.requests,
            status.motion, status.sent_tick,
            status.timeouts + status.frame_errors + status.checksum_errors + status.device_errors);
    return rc || closed;
}
