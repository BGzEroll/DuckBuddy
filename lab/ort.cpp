#include "infer.h"
#include <onnxruntime_cxx_api.h>
#include <sched.h>
#include <sys/mman.h>
int main(int argc, char **v) {
    if (argc != 5 && argc != 6)
        return 2;
    Ort::Env env(ORT_LOGGING_LEVEL_ERROR, "offline");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(atoi(v[3]));
    options.SetInterOpNumThreads(1);
    Ort::Session s(env, v[1], options);
    auto in = s.GetInputTypeInfo(0), out = s.GetOutputTypeInfo(0);
    auto shape = in.GetTensorTypeAndShapeInfo().GetShape();
    int n = in.GetTensorTypeAndShapeInfo().GetElementCount(),
        m = out.GetTensorTypeAndShapeInfo().GetElementCount();
    Ort::AllocatorWithDefaultOptions mem;
    auto iname = s.GetInputNameAllocated(0, mem), oname = s.GetOutputNameAllocated(0, mem);
    const char *a = iname.get(), *b = oname.get();
    auto host = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Samples samples(v[2], n, m);
    std::vector<float> y(m);
    auto output = Ort::Value::CreateTensor<float>(host, y.data(), m,
                                                  out.GetTensorTypeAndShapeInfo().GetShape().data(),
                                                  out.GetTensorTypeAndShapeInfo().GetDimensionsCount());
    if (argc == 6) {
        // 只读模拟输入。全部样本预先分配，运行时不访问任何外设。
        int count = atoi(v[4]), hz = atoi(v[5]);
        std::vector<Ort::Value> inputs;
        for (int i = 0; i < 64; i++)
            inputs.emplace_back(
                Ort::Value::CreateTensor<float>(host, &samples.x[i * n], n, shape.data(), shape.size()));
        auto run = [&](int i) {
            s.Run(Ort::RunOptions{nullptr}, &a, &inputs[i % 64], 1, &b, &output, 1);
        };
        for (int i = 0; i < 64; i++)
            run(i);
        struct Row {
            long wake, finish;
            int core;
        };
        std::vector<Row> rows(count);
        sched_param pri{60};
        if (mlockall(MCL_CURRENT | MCL_FUTURE) || sched_setscheduler(0, SCHED_FIFO, &pri)) {
            perror("setup");
            return 2;
        }
        long step = 1000000000L / hz;
        long due = ns() + 10000000;
        rusage r0, r1;
        getrusage(RUSAGE_SELF, &r0);
        double maxerr = 0;
        for (int i = 0; i < count; i++, due += step) {
            timespec tick{due / 1000000000L, due % 1000000000L};
            if (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &tick, nullptr))
                return 3;
            long start = ns();
            run(i);
            for (int j = 0; j < m; j++)
                maxerr = std::max(maxerr, fabs(y[j] - samples.ref[i % 64 * m + j]));
            rows[i] = {start - due, ns() - due, sched_getcpu()};
        }
        getrusage(RUSAGE_SELF, &r1);
        pri.sched_priority = 0;
        sched_setscheduler(0, SCHED_OTHER, &pri);
        printf("# hz=%d policy=1 lock=1 work=ort maxerr=%g minor=%ld major=%ld voluntary=%ld "
               "involuntary=%ld\n",
               hz, maxerr, r1.ru_minflt - r0.ru_minflt, r1.ru_majflt - r0.ru_majflt,
               r1.ru_nvcsw - r0.ru_nvcsw, r1.ru_nivcsw - r0.ru_nivcsw);
        puts("wake_ns,finish_ns,cpu");
        for (auto &r : rows)
            printf("%ld,%ld,%d\n", r.wake, r.finish, r.core);
        return 0;
    }
    puts("run_ns,mae,max");
    Report report;
    for (int i = 0; i < atoi(v[4]); i++) {
        auto input =
            Ort::Value::CreateTensor<float>(host, &samples.x[i % 64 * n], n, shape.data(), shape.size());
        long t = ns();
        s.Run(Ort::RunOptions{nullptr}, &a, &input, 1, &b, &output, 1);
        long end = ns();
        double mae = 0, mx = 0;
        for (int j = 0; j < m; j++) {
            double e = fabs(y[j] - samples.ref[i % 64 * m + j]);
            mae += e;
            mx = std::max(mx, e);
        }
        printf("%ld,%.9g,%.9g\n", end - t, mae / m, mx);
    }
}
