# R16 实机运动开发

**后退仍未通过实机验收。** 先看[运动测试和复现入口](WALK.md)。后文为之前的起落和换版基线。

## 双向起落和控制器换版实验

**新板实机已完成一次卸力接管、A 起立交接、坐稳、换版、B 再起立交接和坐稳。** 仍有后倒和接管触地风险。动作须取得授权并有人在旁防跌。实际使用及失败记录见 [连续换版验收](CYCLE.md)。

本目录以 `feature/r16-motion` 的 `3c63198` 为基线。正式工程不依赖这里的文件。沿用原 [robot.h](../code/orangepi/io/robot.h)、500 kbps、92 B 快照与同步 50 Hz。无需更新 PDB。

## 模型和来源

[transfer.onnx](transfer.onnx) 为 FP32、opset 17，输入 `obs[1,33]`，输出 `target[1,14]`。前 14 项是最近确认发出的目标，其后 14 项是实测位置。最后五项是躯干俯仰、横滚、俯仰角速度、横滚角速度和目标方向。角度用度、速度用度每秒，起立为 +1，下坐为 −1。按 robot.h 顺序跳过嘴。C++ 负责弧度往返和从重力投影取角，直接使用底层已经修正的角速度。

一个条件径向基网络中，起、坐各有一组局部线性单元，按方向选择，观测距离通过 Softmax 决定各单元权重。动作依赖实测、已发目标、姿态与负载造成的颈角误差。网络没有时钟、步号或动作段输入。接回时直接重用最新反馈及发送历史，预填与延期均以 robot_status 为准。

- 训练 CSV 是精选的初始点和示范，列为 14 个已发角、14 个实测角、俯仰和横滚。起立开头取自本机深垂颈接管。伸展、站立、下坐及低放含上轮成功的 M6 仿真片段。`pickup.csv` 补充点头方向不同的接管样本。`starts.csv` 包含实验分支坐姿、站姿、后倒片段，上一轮跟脚失衡前观测及本轮只读实测折腿姿态。`handoff.csv` 是独立 CPU 仿真的三组站稳及三组低放交接点。训练示范不随程序加载。
- `network.py` 按动作空间弧长放置初始核。`learn.py` 做无梯度策略搜索，对局部增益和动作权重施加相关扰动，并行运行整段物理回合，按回报选优更新。训练中用过早期近似电机速度，后续改为原版 BAM 的 250 速度码换算，重训并以原版 M6 独立复核。
- 先分别训练两个目标的权重，再训练当前深折腿和右脚跟进邻域，比较不同精英和权重插值。`low.py` 施加额外颈部负载学习低放反馈。`clearance.py` 搜索初期头壳间隙，随后用整段回合复选。`resume.py` 用实测收颈增量拟合双腿已收好时的稀疏观测。在原仰头接管版上继续增加 27 个起立和 24 个坐姿单元，目前共 258 个起立单元、92 个坐姿单元。
- `world.py` 在 CUDA 上用 2 ms 物理步、每拍 10 步、M6 摩擦和电机动力学、±1° 齿隙、7.38 V、1.3 A、位置码量化及腿、足、头颈组合投影。对仿真被动关节扩展了初始姿态可表示范围。实际下发仍由原版机器人库判定。GPU 近似实现只服务训练和评估，未替代实际驱动。单进程分拍让出 GPU，默认按该拍耗时的 20% 休眠。

## 离线复现

命令从本目录执行。准备带 CUDA 的 WSL Python 环境，使用 [train/requirements.txt](train/requirements.txt)。可在开发机单独安装 ONNX 和 ONNX Runtime 用于导出。所用 MuJoCo 为 4.2.0，Warp 为 1.20.0。场景和标定复用独立的 [test/r16-autonomous 工作树](https://github.com/BGzEroll/DuckBuddy/tree/7a5358c24f88747625299b7559e58faaaecda088/compat/walk)。按该树 compat/walk/README.md 的仿真准备步骤提供 build/policy-r16 和 build/walk/simulation/bam。作者版本为 `4f95c077e11874ee2eae00cbe75e12a69ad4b0d1`，BAM 为 `a3d02daa3d97c0af5736bc9f47b3209537db7141`。不运行旧板端服务。

`R16` 指向上述工作树，`HOST_ORT`、`ARM_ORT` 指向具有 include 和 lib 的对应 SDK。若在开发机编译再送入 WSL，复制本目录及 build/host，运行时在 WSL 提供 x86_64 的 libonnxruntime.so.1。

```bash
export PYTHONPATH="$R16/compat/walk:$PYTHONPATH"
export LD_LIBRARY_PATH="$HOST_ORT/lib:$LD_LIBRARY_PATH"
make -j3 ORT="$HOST_ORT" offline
python3 test/loop.py suite
make CROSS= OUT=build/host ORT="$HOST_ORT" build/host/regression
build/host/regression "$R16/compat/policy/build/policies"
make -j3 ORT="$ARM_ORT" all build/arm/sim build/arm/manual-sim
```

`test/loop.py` 启动链接虚拟时钟和报文模拟器的 sim，调用实际 robot.cpp、总线编解码、常驻控制器、ONNX 和独立候选进程。用 `LOG=/tmp/loop.json python3 test/loop.py natural physics` 导出逐拍数据和交接位置码。回归测试才链接旧版 rise.cpp。

从交付权重恢复训练状态、验证重导出和独立评估可执行以下命令。

```bash
cd train
python3 checkpoint.py ../transfer.onnx ../build/weights
python3 export.py ../build/weights/{up,down}.npz ../build/check.onnx
cmp ../transfer.onnx ../build/check.onnx
python3 evaluate.py ../build/weights/{up,down}.npz 88044 64 3.5 40
python3 evaluate.py ../build/weights/{up,down}.npz 88045 32 3 45
```

继续训练示例。命令参数依次是方向、控制拍数、代数、种群大小、初始条件列表。去掉 FROM 可从示范初始化。将两个方向的输出传给 export.py 即可生成候选。GPU 接触求解与搜索不保证逐位重复，交付文件可独立复验。

```bash
FROM=../build/weights/up.npz OUT=../build/rise ROBUST=1 SCALE=.86 SEED=992 NOISE=1.15 \
  python3 learn.py up 278 35 40 natural,pausenatural,seat,half,follow,low,deep,curl
FROM=../build/weights/down.npz OUT=../build/sit ROBUST=1 SCALE=1 SEED=159 NOISE=2.2 \
  python3 learn.py down 132 34 40 stand,upright,pausestand,rear
python3 low.py ../build/sit.npz ../build/lower.npz
python3 export.py ../build/{rise,lower}.npz ../build/candidate.onnx
```

## 现场样本和复验

`train/extension.csv` 从后仰前第 121–200 拍截取，列依次为上拍已发目标、当拍实测角、俯仰、横滚、三轴角速度、关节速度、寄存器目标。角度为度，速度为度每秒。每次重置仅取其中一帧作为初态，后续由网络闭环控制。`recover.py` 增补垂颈接管姿态，`contact.py` 同时训练标称与拟合接触，`extension.py` 对跟脚和伸膝邻域继续搜索。`park.py` 增补后靠样本，refine 仅优化接回邻域。从 9e3dda2 的权重提取原始 231/68 单元后才能执行首次扩展。旧板起立参数在 contact 第 19 代基础上混入 20% 的 extension 第 19 代改动，坐姿参数取 park 第 20 代继续 refine 第 13 代。本轮使用 2c43561 的上版起立参数，运行 `transfer_fit.py 输入.npz 输出前缀`，仅将第 18 代第 82 至 125 号单元权重差的 30% 合入，其余及坐姿参数保持不变。`landings.csv` 为五次回坐后第 0、50、144 拍，前三轮用于训练，末两轮用于评估。`restart.csv` 是模拟的短停和长停样本，可用末尾参数 restart 继续训练。`follow.csv` 保留本次失败第 60–151 拍，供 `follow.py 输入.npz 输出前缀` 离线搜索，生成候选未部署。以下复验直接使用交付模型。

```bash
cd train
python3 checkpoint.py ../transfer.onnx ../build/weights
python3 extension.py eval ../build/weights/up.npz
python3 rear_eval.py ../build/weights/{up,down}.npz 58213
cd ..
make CROSS= OUT=build/host ORT="$HOST_ORT" build/host/{busy,r16,r16-long,replay}
build/host/busy
(cd "$POLICIES" && sha256sum --quiet -c "$OLDPWD/../code/orangepi/motion/models.sha256")
cp "$POLICIES"/{hd1910_m6_sitstand_8997,hd1910_standup_clearance_13995,hd1910_walk_m6_lateral_9497}.onnx build/host/
python3 test/loop.py placed cycle-r16
DWELL=250 python3 test/loop.py loose cycle-fitted-r16
python3 test/loop.py tilted hold
python3 test/loop.py held adjust
python3 test/loop.py held held-cycle-r16
python3 test/loop.py rump cycle-fitted-r16
```

`build/host/replay transfer.onnx < record.bin` 仅复算历史记录，输出拍号、单次推理微秒数及 14 维目标，每拍先起后坐。板端使用 `build/arm/replay`。文件布局见 [CYCLE.md](CYCLE.md)。

## 控制与更新

- 只读程序为 `build/arm/shadow transfer.onnx`，初始化、读取、双向交替推理、内存投影及关闭。用 `python3 test/check_shadow.py 采集文件 transfer.onnx` 复算。它不启动总线持有者。
- **以下入口具有运动能力，仅可在批准的范围内使用。** 先遵守[现场交接约定](../docs/MOTION.md)，确认供电、支撑、防跌、服务和总线独占以及实机授权。开发机设置 BOARD 为 SSH 目标、ORT 为 AArch64 SDK。首次 `./debug start` 将持有者、模型和工具放入板端 tmpfs，保留旧版本。启动仅进入空闲会话。
- 一次完整任务用 `./debug cycle v1.cpp v2.cpp`。使用正式站姿网络时指定 POLICIES 为已核对的 r16 权重目录，单轮用 `./debug cycle r16`，两轮换版用 `./debug cycle r16 r16-long`。也可只给一个源文件。两个版本在接管前都已编译、上传、核对 SHA-256 并返回 ready。坐稳后切换文件描述符，下一轮复用同一总线。程序不依赖客户端持续在线。换版失败时查看 `./debug status` 中的 failed、completed、id 和 old。
- 候选按 [client.h](client.h) 在标准输入的 SOCK_SEQPACKET 上交互，先发送五字节 ready。收到 first 时按实测与 last 重建自身历史，首拍保留原目标。正常返回 15 轴弧度目标，嘴被排除。done 表示结束，交回当拍保持上次已发目标。示例只测试站姿保持，两版分别运行 25 和 50 拍，不包含行走。候选失联就取消剩余任务，由常驻策略接回。跌倒后停试并保留查询入口。
- `./debug pause` 保留已发目标，`resume` 恢复，`sit` 取消剩余任务并请求坐稳。调姿时可用 `./debug joints` 查看实测和已发角，`./debug hold` 只接管到暂停，`./debug adjust ID 增量度数` 只发一次指定轴目标，上述操作不属于默认起落流程。已知迟帧、目标过期、拒绝或可恢复的读中断可用 `recover` 恢复采样并暂停。未知事务不得清标记或重发。坐稳后仍持力，低位反馈偏离时继续计算坐姿目标。
- 只有已核实实体支撑才调用 `./debug release-supported`，仍以底层当拍连续低位为准。人已明确接手、可靠承托整机并要求卸力时，使用独立的 `./debug person-supports-whole-robot`。原持有者退出后由人工交接程序核对扭矩，仅解除带力轴并逐轴回读，不追加下坐或增益写入。
- `./debug quit` 仅在无扭矩和无未知事务时退出。更换持有者须先完成有支撑的低放、卸力和回读。`./debug replace-holder` 准备好新版本后请求旧会话退出，核对总线空闲再启动。启动进程退出时可退回旧版本。若新会话已持有总线并报告故障，保留它的查询入口。
