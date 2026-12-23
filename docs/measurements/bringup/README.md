# r16 整机无动作装机验收

2026-12-23 · test/r16-bringup · [操作指南](../../../compat/bringup/README.md) · [机器可读准入报告](qualification.json) · [上轮对照](../policy/README.md)

**已经运行完整原版 robotd 主循环，真实反馈能进 IPC、工作台与影子推理。连续实物运行验收失败，当前不能上力。** 最近一次只读授权缺少合法完成帧。程序停止后保留 1 字节互锁，UART7 打开计数为 0。三轮实机启动前逐台确认扭矩为 0，成功记录的实际写掩码全部为 0。故障后没有重发、卸力写入或再次查询扭矩，最终扭矩状态未复核。没有刷 PDB、替换板上内核模块、改变舵机配置或执行运动。

|类别|结论|依据与限制|
|---|---|---|
|A 模型运行时|PASS|板载 ORT 1.28.3 加载五个模型，同输入复算通过。五模型 [对照表](compare.json) 沿用上轮同哈希基准，本轮另做 [1872 次实机输入复算](audit.json)|
|B Gateway|FAIL|15 台均应答，身份、反馈和零写掩码通过。两次未知交接均按规定停止|
|C 完整只读启动|FAIL|原版 daemon、工作台、实机 IPC、50 Hz 短窗口均通过。实机长测、完整网页在线状态和成功结束未通过|
|D 标定准备|PASS|[回放工作台](workbench.json)验证方向、粗零位、单轴、微调、草稿和模型；[离线版本及中位回滚](simulation.json)通过。实物标定尚未开始|
|E 运动|FAIL|候选零点不符、IMU 静态异常、RAM 参数不符。真实方向、机械限位、电流标度和带载验证均待完成|

## 集成与来源

```mermaid
flowchart TD
  WB[原作者装机工作台与 joint_align] -->|SSH / 只读代理| IPC[robotd JSON-RPC]
  GUI[原版 duckweb 控制台只读覆盖层] --> IPC
  APPS[padd / lifed / voiced / visiond / tofd] -->|控制请求被拒绝| IPC
  CAL[版本目录中的权威配置] --> WB
  CAL --> D[原版 robotd 50 Hz 与 Safety]
  IPC -->|状态订阅| D
  D -->|只读| IO[GatewayIo / C ABI / Hardware]
  IO --> G[逐帧白名单与交接互锁]
  G --> U[UART7 / PDB / IMU 与 15 台 HD-1910]
  U -->|带时间戳的完成帧| D
  D -->|真传感器 + 独立虚拟指令| P[原版 Controller / Observation / ONNX]
  P --> F[独立 Safety 与 FakeIo / 轨迹记录]
```

基于 test/policy-compat 的 cc5eaad。它包含当时和本轮核对的 main 59037b8，保留旧记录及 [GatewayIo](../../../compat/policy/gateway.rs)、[只读出口](../../../compat/policy/guard.hpp) 和原版策略插桩。选择性继承 test/r16-compat 的 fcc3490 中的参数注册表、工作台和 Gateway 语义。可写库仅在临时离线 PTY 测试中使用，部署包没有它。作者版本为 [opi-image-r16](https://github.com/Animan-AI/DuckBuddy/releases/tag/opi-image-r16) 对应的 4f95c077e11874ee2eae00cbe75e12a69ad4b0d1。模型、配置及镜像差异见[锁定表](../../../compat/policy/models.sha256)和[版本审计](../policy/README.md)。

|上游入口|本轮适配|
|---|---|
|ServoBus / FeetechIo|原版检查会写 40、44、46、48、50、51。实机入口直接接 RobotIo 的只读实现，复用 bus_config、单位转换和增益表。单独 init 及直连串口不可用|
|check_registers / present_positions|先独占与全地址扭矩扫描，再做身份、模式、保护和 RAM 差异检查。原版 adopt_startup_pose 使用首个完整 read 采纳位置，不写目标|
|RobotIo|read 取全量 W15，电压温度走 slow_sensors。25 次有效姿态后才允许影子推理。冻结、错误序号、无效样本中止。真实 write、set_gain、set_torque、set_limp 一律拒绝。interpolate_to 仅在旧模拟后端，真实入口移除|
|Controller / Observation|官方 61→14、一次速度历史、网络切换、散射和滤波不改。策略从已加载的同一 Controller 运算，输出只给独立 Safety&lt;FakeIo&gt;。实际状态为 read_only 或 replay，无 gain，未进入已上力或已回中状态。robot.state.targets 是 daemon 保持值，不能当作已执行目标|
|Safety / FallPredictor / ThermalGuard|原版观察、安全和温度路径保留。运动入口被拒绝，跌倒恢复、上力、断电和带载保护没有实物验证。robot.health 只代表 daemon 健康，不代表校准合格|
|IPC|robot.health、robot.subscribe、robot.mode 等保留，gateway.status 区分来源、软件配置、启动寄存器快照、最近一拍、年龄和拒绝计数。shadow.command 只填虚拟 twist、head、body，500 ms 后过期。真实运动 RPC 和通知在进入 intents 前被拦截|
|装机与标定|复用作者的 app.py、agent.py、joint_align/server.py 和参考模型。删去直接串口操作、自动 relax、固件刷写和回中后端。单独的草稿历史、软件偏移、模拟回滚和带证据版本晋级。实时寄存器显示 0–55 为启动快照，56–70 为当前反馈|

## 三轮真实只读测试

![不同测试的有效事务时间，第四图为回放](timing.png)

同一台 A733，专用 IRQ 驱动，UART7 IRQ4 指 **IRQ 亲和 CPU4**，策略线程在 CPU6。两簇临时设置 performance、最高 1.404 GHz 并请求低休眠延迟，结束恢复。三轮数据分别为 [一](robotd.jsonl.gz)、[二](second/robotd.jsonl.gz)、[三](third/robotd.jsonl.gz)。首个姿态采纳读不在逐拍日志中。下表仅统计成功完成帧，失败事务独立列出。P50/P95/P99 按向上取整，单位 ms。

|轮次|反馈帧 / 推理|Hz|事务均值 / P50 / P95 / P99 / 峰值|终止情况|
|---|---:|---:|---|---|
|1|1553 / 1530|49.9996|9.096 / 9.084 / 9.128 / 9.156 / 11.414|31.04 s 后 [请求 1825](fault.log) 超时，0 字节，溢出和线路计数均 0|
|2|194 / 171|49.9950|9.419 / 9.127 / 12.249 / 14.942 / 15.907|人工检查并再次完整断电后启动。[无效或过期](second/fault.log)，上一次授权有合法完成帧，标记为空，具体拒绝字段未保存|
|3|194 / 171|50.0021|9.178 / 9.103 / 9.172 / 12.617 / 12.790|独立重新核实 15 台卸力，控制线程 FIFO15。[请求 466](third/fault.log) 接收溢出，未确认交接，未再访问总线|

首轮采样到虚拟输出平均 9.421 ms、P99 9.640 ms、最大 11.779 ms。间隔绝对抖动 P99 0.974 ms，首台舵机反馈年龄上界 P99 9.098 ms，融合发布年龄上界 P99 7.079 ms。用主机耗时减去同一 MCU 时钟域内的采样相对授权时间，无法知道舵机内部采样时刻。成功记录无序号缺口、IMU 冻结或计算超期。首轮实际停测时有独立的 60 ms 通信超时，不能从成功分布中忽略。资源采集晚于启动，[有效监测窗口](monitor.log)约 10 s，平均 0.028 核，峰值 RSS 35048 KiB，最高 48.55°C。

本轮实机只给零虚拟指令，选择 stand，未用错误标定的目标控制任何设备。开发机 ORT 1.32.0 对三轮全部 1872 次相同输入的动作复算，最大绝对误差 2.38×10⁻⁷。行走切换由回放虚拟指令和 FakeIo 验证。上轮实机影子行走 27 拍全触发限幅的结论仍有效。

### 交接故障的定位与修复范围

1. 第一轮 TX 共 34 B，驱动接受提交后 poll 等待 60 ms，未读到字节。0 字节意味着用户态没收到数据，不能证明 DMA 已上线路、PDB 已授权或从未授权。对照 STM32 bus.cpp 和 transport.cpp，线路错误或未通过长度、CRC 的授权可能静默丢弃。未观测到 MCU 内部状态。不能把第一轮定性为接收溢出或时钟问题。
2. 第三轮共收 732 B、14 次读取。原始总线前缀的同步读和 15 个状态包长度、ID 顺序、错误字及校验和全部通过，共 338 B。随后的 D5 52 仍在，仅剩 394 B，长度字段变成 42 08，即 1090 B。42 08 恰是首台位置 2114，前 12 台的原始 15 字节反馈从异常帧偏移 2 开始按 19 B 步长逐项吻合。正常第一个位置应在偏移 33。按正常完成帧长 424–425 B 判断，缺失约 30–31 B。没有重建或接受这份损坏的完成帧。[离线核对脚本](../../../compat/bringup/audit.py)
3. 驱动累计 overrun +1，线路错误 0。该计数混合了 UART OE 和软件 FIFO 满。一次合法业务约 763 B，软件 FIFO 4096 B，单笔授权且上笔读空，更符合硬件 FIFO 溢出。64 B FIFO 在 1 Mbps 下约能容纳 640 µs，16 B 水位后约剩 480 µs。高优先级用户线程无法消除 IRQ 服务空窗。两次短窗口相近，但第二次有合法交接，不能将其与第三次归为同因。尚无中断关断区间或逻辑分析仪证据。
4. [主机 UART](../../../code/orangepi/io/uart.cpp) 区分提交失败、poll、read、超时和 RX 满，输出序号、分块数和原始 TX/RX。EINTR 只恢复同一接收等待，保留原截止时间。只有驱动可证明未提交时才撤回本次占位并退出。核对过的设备错误有合法交接；无效交接保留互锁。最后版本只对单次完整但晚于 20 ms 的交换记超期、丢弃策略拍，下一周期再读，不能沿用旧观测。其他异常停止，绝不重发未知事务。
5. [PTY 故障注入](wire.log)覆盖信号中断、分包、坏 CRC、旧序号、截断、迟到和静默。遍历 65536 序号，1825 与实机 TX 一致。延时和静默均复现停发。原 100 Hz 的历史失败缺少原始字节，不能直接归为本轮原因。
6. [候选 RX DMA](../../../code/orangepi/driver/rx_dma.h) 默认关闭。沿用 codex/a733-lab 的 A733 BMODE 与 fake_rx 通道，改用 16 KiB 单描述符循环接收，200 µs 计时器读取剩余计数，按实际进度送原 FIFO。长度、序号、CRC 与交接仍由同一主机栈核对。DMA 不以固定 425 B 作为成功条件。模块已交叉构建，vermagic 匹配 6.6.98-sun60iw2，GCC 14.2 与 BSP 11.2 不同。[窗口测试](ring.log)覆盖 16384 个尾指针、65536 个分片 INFO、10000 次延迟收取。**没有在板上装载。** BSP 的 residue 精度、部分包、DMA 首次调度和回绕仍需实测。厂商驱动释放后保留扩展描述符指针，沿用提供者生命周期分配，不宜循环装卸。
7. 下一次建议先在独立台架、舵机隔离时查 TX、DE、PDB RX、回复与 OE 时间对应，再选择可回退的测试模块开启 rx_dma=1。验证 INFO、短错误帧、合法只读与分包、IRQ 负载和退出后，再做全量 50 Hz 10–30 分钟长测。不要用当前互锁状态试装模块或发探测帧。

## 原版应用与校准

- [实机工作台](live-workbench.json)通过 SSH 实际取得 15 台寄存器、关节和重力，原作者模型渲染出[实时、零位和 Home](third/images.log)。[实机网页请求](live-board.json)拿到了 5 个模型和 15 台信息，但汇总期间 daemon 已因故障退出，后端变为 offline，因此完整在线网页状态未验收。浏览器首次检查发现默认扫描到 ID 20、只显示 11 台，已修到 24，复测显示全部 15 台。
- [板端回放与服务](board.json)使用同一 ARM64 robotd 循环读首轮记录。另开临时用户单元启动官方 padd、lifed、voiced、visiond、tofd，复用原 duckweb 控制台。原版运动单元始终未启用。网页覆盖层强制禁用操作、显示回放，不开启远程大脑。padd tap、生命周期、视觉和 ToF socket 均存在，语音进程加载离线模型。工作台另测真实 ToF 约 15 Hz、摄像头 960×540 共 24 帧。没有测真实手柄配对、语音识别准确率、扬声器人耳效果、云服务或任何运动。
- [回放监测](replay.jsonl)持续 653.12 s，平均 50.000 Hz，零 missed，平均 0.100 核，峰值 RSS 36232 KiB、最高 54.99°C。这是重复历史输入的服务长测。12 类运动和控制 RPC 及一条通知被拒绝，shadow.command 切至 walk，UART 打开计数 0。原作者 robotd-dev 等 no-motion-lab 条件未移除。工作台可启动和停止适配单元。安装脚本已完成板端增量升级，本地临时 HOME 和模拟 systemd 另测恢复和卸载。
- [QEMU ARM64 FakeIo](qemu.json)执行 init、homing、站、走、坐、起身、叼取、翻滚和 relax。[PTY 与内存夹具](pty.log)验证六字节目标、单轴卸力与恢复、失去交接后阻断、零位备份和失败回滚。回归通过 robotd 116、duck-control 113、robotd-params 30、policy-shadow 28 项 Rust 测试。启动时可选 /run/robotd/identity.json 的父目录不存在，原作者记录告警，未测试 updater 的身份发布。
- 作者 HD-1910 装机流程使用 HLS 0x0B 进行中位同步，保存前读旧 31 号偏移、位置和扭矩，备份 TOML 与旧偏移 JSON，解锁 55，计算目标，操作后重新锁定并检查位置、偏移及锁状态。历史 Gateway 模拟通过对 31 号的写入模拟等效校正，和原厂 0x0B 的实物等价性未确认。坏回读时模拟按逆序恢复旧偏移及锁。真实端只保存软件草稿，既不把 offset 强行清零也不在未知交接时执行回滚。

## IMU 与执行器准入

[原始转换](../../../code/pdb/stream.cpp)配合[初始化](../../../code/pdb/imu.cpp)使用 SPI 模式 3、BDU、地址递增、0xF8 FIFO 读突发。按三组 7 B 读取，低字节在前，按 TAG_CNT 与原生时间戳配对。0x17=2 对应 ±8 g、0.244 mg/LSB，0x15=3 对应 ±1000 dps、35 mdps/LSB。[ST 数据手册](https://www.st.com/resource/en/datasheet/lsm6dsv16x.pdf)和[应用说明](https://www.st.com/resource/en/application_note/DM00851721.pdf)分别用于核对量程和 SFLP 输出。六轴/融合实测发布序号约 996.48/498.22 Hz。SFLP 的 XYZ 半精度恢复 Hamilton WXYZ，在 y,x,−z 候选安装下由四元数逆旋转求机身重力；PDB 比力反号归一化作对照。不重复扣陀螺零偏，不强制 Ready。

[六面拟合和本轮复算](imu.json)得到对置中点约 [0.401,0.763,5.848] m/s²，三轴响应约 0.990、0.990、0.991。旧六面用这些参数回代的模长均在 9.806–9.818，属于样本内拟合。单纯量程差无法解释 Z 轴如此大的非零中点。新静态原始均值模长 3.655，修正后 9.432，与 SFLP 重力方向差 14.83°。未修正比力与 SFLP 仅差 1.23°，四元数相对硬件比力平均方向差 0.33°。两路共享传感器，不能证明真实竖直。陀螺均值减硬件 bias 后残差模长 0.000259 rad/s。无独立水平仪与动态运动证据，暂不将离线校正送入原版策略。下次应同时测外部倾角、装配应力、量程寄存器读回、正负六面与低速倾斜轨迹。

15 台均为 0x1F0A、3.46、波特率码 0、位置模式、0–4095、卸力、锁定。19=4。按[飞特 HLS 内存表](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-hls/)是启用过热卸载，未启用电压及过流卸载。状态 65 为零只能说明当前未报告故障。28 和 44 都是 500，46=0、48=1000、41=0，运行 P/D 为 32/40。目标 RAM 差异逐台列在 qualification.json 的 register_plan_only。目标应依据配置及实测标度计算，不能直接复制。

[飞特型号页](https://ftservo.github.io/ftservo-wiki/products/models/hd-1910-c001/main/)缺少此型号专用寄存器确认。HLS 通用表对 28、69 使用 6.5 mA/count，69 指电机相电流。作者 [FeetechIo](https://github.com/Animan-AI/DuckBuddy/blob/4f95c077e11874ee2eae00cbe75e12a69ad4b0d1/duck-control/src/feetech.rs)按其台架取 0.65。1300 mA 会分别给出 200 或 2000，不能靠卸力读数或电源输入电流直接裁决。需要 3.46 固件专属表或经许可的独立单轴参考测量，分别核实限制与反馈标度。机械方向和限位未验证，候选映射最坏偏差仍是右髋俯仰约 189°，触发原作者 100° 拒绝条件。

## 交付时状态与最少人工事项

- 当前板载适配版 robotd 哈希为 `10b141f87fa1091d67e29e1b6680be0a278d2463a2f02efc50f05551001822ee`，与最终构建一致。原 robotd、active.toml 哈希与上轮相同。ctrl 线程调度随退出结束，原 governor、最高频率及 IRQ 亲和已恢复。适配只读单元 failed、回放 inactive、临时服务停止，原 duckweb-dev 恢复 active。未安装候选 RX DMA。
- 保持固定并保留互锁。下一次集中安排整机断电与线路测量，先解决接收和无回包问题。然后统一核对关节 ID、方向、机械零点与有效行程，配合水平及六面基准测 IMU。最后核实电流比例和保护条件，重新评估上力准入。本轮不具备直接执行 Home 或站立的条件。
