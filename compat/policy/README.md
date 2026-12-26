# r16 只读策略中间件

[当前硬件](../../docs/ORANGEPI.md) · [测量](../../docs/measurements/direct/README.md) · [Rust 适配](gateway.rs) · [关节映射](mapping.toml)

独立 policy-shadow 使用 [直连 hardware 和独立 I/O 线程](bridge.cpp)，不能启用写入。Rust 保留 GatewayIo 作为上层类型名，旧记录默认 direct=false。直连数据只扣除同一帧 SFLP 提供的陀螺零偏，再转到机身坐标。r16 由板载四元数投影重力。运行不需要手动采集 IMU 数据，不加载六面拟合或历史偏移。只有[整机实验入口](../walk/README.md)使用显式控制模式。

## 从源码构建

在 Linux 仓库根目录开始。实测 Rust 1.100.1、GCC 14.2、Python 3.13。需要 Git、curl、tar、xz、patch、C++17 和 Rust 2024 工具链。ARM64 交叉编译需安装 aarch64-linux-gnu-g++ 和对应 Rust target。板端运行不需要 Cargo、Python ONNX 或 NPU。

```bash
cd compat/policy
./prepare.sh
source ./env.sh
cargo build --locked --release
cargo build --locked --release --target aarch64-unknown-linux-gnu
```

准备脚本用固定提交的 git archive 展开到仓库根目录的 build/policy-r16，单独保存未插桩的控制器，提取原版电池和回中拒绝函数，在副本应用 [trace.patch](trace.patch)。本地无该提交时取官方源码。五个模型优先从资料目录只读复制，缺失时校验并解包官方升级包。脚本会刷新 compat/policy/build 内的候选配置，标定修改请另存。模型和 walk 配置由 [models.sha256](models.sha256) 锁定，启动时重复校验。上游代码的许可证及声明见展开目录 LICENSE、NOTICE。没有运行上游安装脚本。

## 使用

建议通过 [整机 robotd 和工作台](../bringup/README.md) 验证，使用同一套映射。独立入口支持 synthetic、paced、sync 和 replay。只有 sync 访问实机，须先确认机械固定、卸力、单主机和无互锁。旧异步网关已删除，真实访问始终由 periodic 调度。上一轮的 [基线](../../docs/measurements/policy/README.md) 和兼容脚本可在 53b70a8 找回。
