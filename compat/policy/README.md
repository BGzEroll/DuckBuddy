# r16 只读策略中间件

[实机结论和版本表](../../docs/measurements/policy/README.md) · [只读出口](guard.hpp) · [Rust 后端](gateway.rs) · [候选标定](mapping.toml) · [检测工具](preflight.py)

**当前禁止上力。最后一次异步采集中，PDB 未确认交接。需要人工检查、完整断电重启并重新确认总线和扭矩。在此之前只能执行离线命令。** 请勿清空事务标记、运行原版 robotd、装机程序或任何写入工具。停止程序不能证明卸力。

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

## 完全离线的回归、回放和图表

以下命令从 compat/policy 执行。ORT_DYLIB_PATH 应指向与运行机器架构相同的 ONNX Runtime 动态库。开发机可在独立 venv 安装 onnxruntime、numpy、matplotlib，后两者用于跨平台对照和画图。画中文图需 Noto Sans CJK SC。测试程序的 STOP 和 handover unknown 来自故障注入。

```bash
source ./env.sh
export ORT_DYLIB_PATH=$(python3 -c 'import pathlib,onnxruntime as o; print(next((pathlib.Path(o.__file__).parent/"capi").glob("libonnxruntime.so.*")))')
./test.sh
cargo test --manifest-path ../../build/policy-r16/Cargo.toml --release --locked -p duck-control -p robotd-params
cd build
./release/policy-shadow synthetic 800 sweep offline
./release/policy-shadow replay 150 zero replay-a fixtures/sync0/samples.jsonl
./release/policy-shadow replay 27 sweep replay-b fixtures/async1/samples.jsonl
python3 ../preflight.py replay-b
python3 ../compare.py fixtures/{sync0,async1,synth,skills}/trace.jsonl
```

实机记录的 Preflight 预期返回 1。查看 FAIL 后再分别执行其余命令。

```bash
python3 ../preflight.py fixtures/sync0
python3 ../preflight.py fixtures/async1
python3 ../plot.py fixtures/sync0 fixtures/async1 bench.png
```

test.sh 自动解出 [raw.tar.xz](../../docs/measurements/policy/raw.tar.xz)。也可以在空目录解包后直接分析，无需 Rust、ORT 或设备。Preflight 仅用 Python 标准库。输出目录必须是新路径，回放按原记录的时间戳施加速度延迟，尽快计算，不重发任何报文。跨架构递归运行会累积上一拍的误差，compare.py 用 ARM 记录的同一输入逐帧比较。合成和回放的 startup、motion 总是 NOT_TESTED。

## 板端部署与使用

只把下列独立文件复制到普通用户的临时目录。不替换系统服务、活动配置或原作者程序。任选支持 ARM64 的 ONNX Runtime，本次用板载 1.28.3。将 ORT_DYLIB_PATH 指向实际库的绝对路径。

```bash
# 从 compat/policy/build 打包
tar czf shadow-arm64.tar.gz policies mapping.toml walk-hd1910.toml \
    -C aarch64-unknown-linux-gnu/release policy-shadow -C ../../.. preflight.py
```

在板上解包目录运行 `./policy-shadow paced 9000 sweep bench-cpu` 可先做 180 秒无设备推理。模式由第一个参数明确指定，绝不自动切换。完整语法为 `policy-shadow MODE 帧数 SCENARIO 新目录 [回放源]`。帧数不含预热的 24 拍。

|模式|输入和调度|
|---|---|
|synthetic / paced|合成的 Home 附近反馈。前者尽快计算，后者按 20 ms 绝对节拍运行|
|replay|逐行读取 samples.jsonl。异步记录须含从 tick 1 开始的两个连续反馈，第二个供策略使用|
|sync|真实只读，50 Hz 同步 EXCHANGE，15 台全部 15 字节|
|async|真实只读，先全量填充，再 100 Hz 的 6 字节高频和两台轮换 9 字节低频，每两拍推理一次|

|场景|传给控制器的虚拟输入|
|---|---|
|zero|零指令，由原控制器选站立网络|
|sweep|每 100 拍切换，前进、后退、侧移、转向、头部、静止、机身姿态和静止。输入位于 robotd 的命令平滑之后|
|skills|坐下、起身、叼取和翻滚的虚拟策略切换。500 帧可覆盖五个阶段含站立|
|handoff|在 sweep 基础上模拟启动时的 reset、0.2 命令平滑和 0.8 s 目标过渡。以模型 Home 作为虚拟起点，不改变传感器读数或声称曾到达 Home|

**仅限后续解除交接故障且获准只读复测后。** 先确认整机支撑、所有旧客户端已退出、PDB 和舵机已重新上电、UART7 归属正确且无打开者，设备未处于 E902 模式。独立扫描可用 C++17 编译 scan.cpp 并链接 code/orangepi/io 下的 uart.cpp、pdb.cpp。每次实机模式本身也会独占端口、检查 INFO、依次只读 0–253 中除 200 的地址的 40 号寄存器。只允许探测空地址时的合法 PDB 结果 3。必须恰好找到配置表对应的 15 台，全部卸力，再检查 0–70、暂存写及寄存器中的 ID。发现已上力、缺失、额外设备、异常交接或其他控制者立即停下，交由人工处理。

后续只读复测可单独选择 `taskset -c 6 ./policy-shadow sync 150 zero run-a` 或 `taskset -c 6 ./policy-shadow async 150 sweep run-b`。每次执行后立即对新目录运行 `python3 preflight.py run-a` 或相应命令。禁止在上一次出错后直接串行运行下一项。板端普通用户默认无实时调度权限。异步程序继承现有 Periodic 的 CPU7 和 FIFO20 请求，未获权限时内核按普通策略运行。报告中的实时调度试验只临时赋予该进程实时优先级上限 20，策略线程 FIFO15、CPU6，未修改设备参数或常驻系统配置。

## 输出与边界

- meta.json 保存参数、候选映射、Home、作者范围、五模型校验加载与预热总时间、15×71 原始寄存器。seed.json 保存 B 的初始全量读。samples.jsonl 按 I/O 频率保留解码后原始计数、状态、时间戳、IMU、请求和完成掩码。原始 UART 电平及 DMA 字节流未采集。
- trace.jsonl 每个有效策略拍记录完整观测、原始动作、散射缩放、滤波、虚拟限幅、15 个编码器计数、增益、状态和分段耗时。新增 proposed 为过渡后、安全限幅前的目标。第 10 槽是嘴，虚拟 mask 为 0x7dff，实际写掩码固定 0。输出只进入 Safety&lt;FakeIo&gt;，不反馈给观测。只有真实解码器就绪才调用该监督器。
- done.json 仅在成功收尾后写出。实机还需停止周期线程并逐台重新确认卸力。失败时查看 stderr、failure.json 和残留的原始记录。进程被杀可能留下不完整日志，缺少 done 不能判为完成。preflight.json 和 timeline.csv 分别用于资格审查和时序分析。任一 FAIL 返回非零，WARN 或 NOT_TESTED 不能作为上力授权。
- GatewayIo 实现 RobotIo，读路径复用 Hardware/Periodic。写、增益、扭矩和单关节卸力一律返回错误。C ABI v1 无写函数，Rust 用独占非跨线程句柄，C++ 在析构释放串口前停止工作线程。周期提交只返回票号，必须逐次核对完成帧、票号、tick、序号、结果和三个掩码。没有补发。旧周期数据不会替代本拍错误。
- guard.hpp 在实际 UART 发送前用项目编码器重建允许的完整字节串，逐字节核对。只允许 INFO、指定 ID 的 40/1 与卸力确认后的 0/71 单读、对应 ID 顺序的零写 EXCHANGE。无通用裸串口入口。授权前置位 /dev/shm/duck-policy.transaction，完成校验后清零。还检查旧后端的交接标记。标记只在本次系统启动内有效，其他程序未必遵守。**不要删除标记、换工具绕过、轮询重试或以重启 Linux 代替整条链路断电检查。**
