#include "infer.h"
#include <onnxruntime_cxx_api.h>
int main(int argc, char **v) {
    if (argc != 5)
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
