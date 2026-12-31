#include "control.h"
#include "../io/bus.h"
#include "../io/servo.h"
#include <cstdio>
#include <cstring>
#include <csignal>
#include <poll.h>
#include <unistd.h>
#include <sstream>
#include <iostream>
#include <vector>
#include <memory>

namespace
{
    using namespace motion;
    volatile sig_atomic_t interrupted = 0;
    void stop(int)
    {
        interrupted = 1;
    }

    void status(const robot_sample &s, robot_session *link, const char *phase, uint32_t stable)
    {
        robot_status v;
        robot_get_status(link, &v);
        printf("tick=%u phase=%s stable=%u ready=%u low=%u torque=%04x uncertain=%04x blocked=%u sent=%u "
               "motion=%u requests=%u "
               "gravity=%.4f,%.4f,%.4f\n",
               s.tick, phase, stable, s.ready, s.head_low, v.torque, v.uncertain, v.blocked, v.sent_tick,
               v.motion, v.requests, s.imu.gravity[0], s.imu.gravity[1], s.imu.gravity[2]);
    }

    void joints(const policy::feedback &s)
    {
        for(uint32_t j = 0; j < robot_axes; j++)
        {
            printf("id=%u deg=%.2f mA=%.2f\n", servo::ids[j], s.position[j] / policy::rad, s.current_ma[j]);
        }
    }

    // 只读分支没有控制状态机，也不消费运动命令。
    int32_t shadow(robot_session *link, policy::model &model, uint32_t count)
    {
        struct row
        {
            uint64_t start, finish, planned;
            double accel;
            policy::pose q;
        };
        std::vector<row> rows(count);
        policy::feedback feedback;
        robot_sample s;
        for(auto &r : rows)
        {
            if(interrupted)
            {
                return robot_error;
            }
            int32_t rc = robot_read(link, &s);
            if(rc != robot_ok)
            {
                return rc;
            }
            feedback.update(s);
            auto q = model.infer(policy::net::stand, s.imu, feedback, {}, 0, .6);
            policy::limit(q);
            if(!servo::transition(q.data(), s.joints, policy::active, r.q.data()))
            {
                return robot_denied;
            }
            r.planned = bus::now();
            r.start = s.start_ns;
            r.finish = s.finish_ns;
            auto a = s.imu.accel;
            r.accel = std::hypot(a[0], a[1], a[2]);
        }
        status(s, link, "shadow", 0);
        printf("start_ns,finish_ns,planned_ns,accel_norm");
        for(uint32_t j = 0; j < robot_axes; j++)
        {
            if(policy::active & (1u << j))
            {
                printf(",id%u_rad", servo::ids[j]);
            }
        }
        puts("");
        for(auto &r : rows)
        {
            printf("%lu,%lu,%lu,%.9f", r.start, r.finish, r.planned, r.accel);
            for(uint32_t j = 0; j < robot_axes; j++)
            {
                if(policy::active & (1u << j))
                {
                    printf(",%.9f", r.q[j]);
                }
            }
            puts("");
        }
        return robot_ok;
    }

    bool parse(const std::string &line, command &cmd)
    {
        if(line == "take")
        {
            cmd.what = request::take;
        }
        else if(line == "stand")
        {
            cmd.what = request::stand;
        }
        else if(line == "stop")
        {
            cmd.what = request::stop;
        }
        else if(line == "sit")
        {
            cmd.what = request::sit;
        }
        else if(line == "rest")
        {
            cmd.what = request::rest;
        }
        else if(line == "release supported")
        {
            cmd.what = request::release_supported;
        }
        else if(line == "abort")
        {
            cmd.what = request::abort;
        }
        else if(line == "resume")
        {
            cmd.what = request::resume;
        }
        else
        {
            std::istringstream in(line);
            std::string word;
            auto &v = cmd.velocity;
            if(!(in >> word >> v[0] >> v[1] >> v[2] >> cmd.seconds) || word != "move" || (in >> word) ||
               !(cmd.seconds > 0 && std::isfinite(cmd.seconds)) ||
               !std::isfinite(std::hypot(v[0], v[1], v[2])))
            {
                return false;
            }
            cmd.what = request::move;
        }
        return true;
    }

    int32_t run(robot_session *link, policy::model &model)
    {
        int32_t rc = robot_authorize(link);
        if(rc != robot_ok)
        {
            return rc;
        }
        control c(model);
        robot_sample s;
        puts("运动会话，尚未上力。status | take | stand | move vx vy yaw seconds | stop | sit | rest | "
             "release supported | abort | resume | quit");
        puts("退出不卸力。release supported 表示现场已确认头部和整机有实体支撑。");
        bool low = false;
        while(!interrupted)
        {
            command cmd;
            bool report = false;
            pollfd input{STDIN_FILENO, POLLIN, 0};
            if(poll(&input, 1, 0) > 0)
            {
                std::string line;
                if(!std::getline(std::cin, line) || line == "quit")
                {
                    break;
                }
                report = line == "status";
                if(!report && !parse(line, cmd))
                {
                    puts("命令格式错误");
                }
            }
            rc = robot_read(link, &s);
            if(rc != robot_ok)
            {
                return rc;
            }
            if(interrupted)
            {
                break;
            }
            auto old = c.name();
            rc = c.tick(link, s, cmd);
            if(rc < 0)
            {
                return rc;
            }
            if(!c.accepted)
            {
                puts("当前状态不接受该命令");
            }
            if(rc == robot_deferred)
            {
                puts("增益已确认，当拍目标延期");
            }
            if(c.state == phase::parked && low != bool(s.head_low))
            {
                puts(s.head_low ? "低位稳定，仍在持力，现场确认实体支撑后方可释放"
                                : "已离开稳定低位，保持支撑");
            }
            low = c.state == phase::parked && s.head_low;
            if(report || cmd.what != request::none || old != c.name() || s.tick == 25 ||
               (c.state == phase::seated && c.stable == 23) || (c.state == phase::stand && c.stable == 50))
            {
                status(s, link, c.name(), c.stable);
            }
            if(report)
            {
                joints(c.sensed);
            }
        }
        return robot_ok;
    }
} // namespace

int main(int argc, char **argv)
{
    if(argc < 2 || !((argc == 2 && !strcmp(argv[1], "status")) || (argc == 3 && !strcmp(argv[1], "run")) ||
                     (argc == 4 && !strcmp(argv[1], "shadow"))))
    {
        fprintf(stderr, "duck status | duck shadow MODEL_DIR TICKS | duck run MODEL_DIR\n");
        return 1;
    }
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    setvbuf(stdout, nullptr, _IOLBF, 0);
    robot_session *link = nullptr;
    int32_t rc = robot_error;
    try
    {
        std::unique_ptr<policy::model> model;
        if(argc > 2)
        {
            model = std::make_unique<policy::model>(argv[2]);
        }
        link = robot_init(1);
        if(!link)
        {
            fprintf(stderr, "初始化失败，检查总线交接、扭矩和板端版本\n");
            return 1;
        }
        if(argc == 2)
        {
            robot_sample s;
            rc = robot_read(link, &s);
            if(rc == robot_ok)
            {
                policy::feedback f;
                f.update(s);
                status(s, link, "off", 0);
                joints(f);
            }
        }
        else if(argc == 4)
        {
            uint32_t count = 0;
            std::istringstream n(argv[3]);
            if(argv[3][0] != '-' && n >> count && count && n.eof())
            {
                rc = shadow(link, *model, count);
            }
        }
        else
        {
            rc = run(link, *model);
        }
    }
    catch(const std::exception &e)
    {
        fprintf(stderr, "%s\n", e.what());
    }
    if(!link)
    {
        return 1;
    }
    if(rc < 0)
    {
        fprintf(stderr, "控制停止 rc=%d，检查实体支撑和事务状态，未卸力\n", rc);
        return 1;
    }
    int32_t end = robot_shutdown(link);
    if(end != robot_ok)
    {
        fprintf(stderr, "退出状态 %d，舵机可能仍有力，请保持实体支撑\n", end);
    }
    return end == robot_ok ? 0 : 1;
}
