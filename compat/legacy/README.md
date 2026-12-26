# 仅供历史回放

这些 1 Mbps 协议与旧 C++ 代码只供 compat 下的旧日志、内存夹具和 PTY 测试。串口入口限制为模拟端口和测试文件。正式构建、板端部署和只读 robotd 使用 code/orangepi/io/direct.cpp。旧 E902 和台架工具完整版本保留在 53b70a8，不得对 500 kbps 设备使用。
