# Orange Pi Zero 3W / Allwinner A733 平台能力与选型依据

在这块 A733 的原厂内核上，分开调度周期计算、总线访问和视觉处理后，台架同时维持了 **1 kHz 模拟策略计算、100 Hz 只读 PDB 通信和约 30 FPS 的 1080p 检测与编码**。这组数据来自一次 31 分钟的联合负载。完整机器人闭环还要计入传感器数据年龄、总线交接、控制输出和执行器响应，尚无相应的整机频率或安全余量结论。

|要解决的问题|优先查阅|
|---|---|
|现有程序能调用什么，哪些实现需要另行评估|[适用范围](#适用范围) · [能力矩阵](#能力矩阵)|
|给控制任务留多少时间、算力和热余量|[联合负载基线](#联合负载基线) · [CPU 与实时调度](#cpu-与实时调度)|
|串口为何丢包，能否交给 DMA 或协处理器|[UART7 与 PDB](#uart7-与-pdb) · [E902 与系统管理](#e902-与系统管理)|
|视觉运算放在哪里，哪些缓冲区可以复用|[GPU 计算与共享内存](#gpu-计算与共享内存) · [NPU 部署与排队](#npu-部署与排队) · [实拍视觉流水线](#实拍视觉流水线)|
|哪些资源可能拖慢整机|[外设与共享资源](#外设与共享资源) · [架构选择与未决边界](#架构选择与未决边界) · [证据索引](#证据索引)|

## 适用范围

**基准日期为 2026-12-20。** 主线以 [`88ee2c0`][main] 为准，安装和调用以 [ORANGEPI.md](ORANGEPI.md) 为准。表中“实验”表示实现保存在 `codex/a733-lab`，即使实机通过也没有随本文进入 main。“镜像”指板上已有的驱动、库或工具。“实机”只覆盖注明的配置和样本期，“受限”含短测或仅部分链路验证，“离线”限编译、模拟或静态核查，“未验”无相应实机证据，“失败”保留试验中的反例。

- **硬件与系统**　Zero 3W、A733、HAT、STM32G031F8P6 PDB、LSM6DSV16X、IMX219、VL53L5CX、双麦和扬声器。作者镜像 Orange Pi 1.0.2 Trixie，Debian 13.6，AArch64，`6.6.98-sun60iw2` SMP PREEMPT，HZ=250、NO_HZ_IDLE、`arch_sys_counter`。约 3.8 GiB 可见内存，系统 SD 为 `mmcblk1`，枚举约 29.3 GiB。根 compatible 沿用 `orangepi-4-pro`，识别板型需同时看发行信息、DTB 与外设。已启用项目 UART7 覆盖层和专用驱动。[镜像清单][inventory] · [设备与电源域][resources]
- **执行条件**　系统可见 GICv3、wakeupgen、DMAengine、IOMMU 和 DMA heap。实验临时更换模块、亲和性、频率与 PM QoS，保留原厂热保护。实际运动服务隔离，PDB 仅用空载荷 INFO、IMU，未通过这些请求检查舵机在线数。相机接回后的“合装”指外设接通。机械结构、外壳风道、最终散热、供电和运动负载仍未按成品验证。没有直接的整板功率或能效测量。[接线核对][live] · [联合负载配置][runner]
- **数字口径**　周期延迟从单调时钟的计划释放点起算，完成时间包含唤醒延迟。视觉延迟从 V4L2 驱动时间戳起算，取两条处理路径较晚的完成点。CPU 进程占用以一核为 100%，整机忙碌率用全核统计。P99.9 表示 99.9 分位，最大值仅为观测最大。结果没有跨板、跨镜像或跨环境温度的保证。

## 能力矩阵

|模块与接口|归属及状态|代表性结果|工程用途与约束|
|---|---|---|---|
|A76 / A55，Linux affinity、FIFO、NEON|主线有线程调度，实验有算力与并发实测|CPU7 模拟策略最慢 515 µs，CPU5 可调度 1080p 视觉|时限敏感计算用大核，先隔开调频和 IRQ 干扰|
|UART7，`/dev/pdb-uart7`|主线 TX DMA、RX IRQ，实验 RX DMA 实机受限|100 Hz 只读 IMU 长测 186,600 次成功|定长与变长采用不同接收边界|
|STM32 PDB，Gateway|主线实机|既有 15 台台架 100 Hz 交换，六轴与融合约 997 / 498 Hz|由 PDB 管共享单线事务和本地采样，主机读取最新值|
|PowerVR BXM-4-64，CL / VK / GLES|镜像驱动，实验实机|特定 CL FP32 向量循环 56.95 GFLOP/s|算术密集任务、诊断叠加，半精度与外部内存须核验|
|VIP9000 系列，VIPLite / NBG|镜像驱动，实验实机|YOLOv5 单跑约 36.4 FPS，联合约 29.95 FPS|适合感知网络，小网络可能排队数十毫秒|
|CAM2，MIPI CSI、VIN、ISP、V4L2|实验实机|1080p NV12 约 29.95 FPS|长曝光会降帧率，3A 与几何标定有限|
|G2D，BITBLT、DMA-BUF|实验实机|合成 720p NV12 缩放并转 640×360 ARGB 约 4.11 ms|优先做缩放、旋转，需校验像素和布局|
|VE / VE2，CedarC、OMX|实验实机及短测|实拍 H.264 长测，H.265 实拍短测，MJPEG 有合成源验证|编码与推理重叠，检查解码和排空|
|DMAengine、DMA-BUF、NSI PMU|镜像与实验，受限|可以跨多个引擎复用 fd，长测总带宽中位 6.30 GB/s|同步所有权，不能推定驱动无复制或带宽已饱和|
|VL53L5CX，I²C2、ST ULD|实验实机|8×8 约 15 Hz，4×4 约 60 Hz|近距感知，保留分区状态和读完时间|
|TLV320AIC3104，ALSA、I²S0 双向 DMA|实验实机及受限|双通道 48 kHz 录放长测零 xrun|真实 AEC 和方位估计未验收|
|AIC8800，Wi-Fi、BlueZ|实验实机及受限|局域网 UDP 长测收齐，最慢 376 ms|异步遥测，蓝牙仅有发现与共存对照|
|SD，O_DIRECT、fdatasync|实验实机|饱和顺读约 23 MiB/s，独立写尖峰超过 500 ms|日志隔离，预热模型与页面|
|E902，CLIC、SRAM、消息箱|主线有实验加载器，短时实机，新调度器离线|10 kHz 定时器短测，空载荷 IPC 中位 8.83 µs|正式启动保留原厂 SCP，常驻接管未验|
|PREEMPT_RT|实验离线|两套内核与配套模块完成构建|未启动，驱动兼容性和收益未知|

## 联合负载基线

### 一个有明确条件的参考布局

[长测报告][deep]的 `steady` 组选用普通 PREEMPT，两个簇使用 performance，上限分别为 A55 1014 MHz、A76 1196 MHz。应用按核绑定，未通过启动参数独占 CPU，仍有内核工作可进入实时核。非绑定 workqueue 掩码为 `3f`，持有 `cpu_dma_latency=0` 请求。下表给出当时的**有效**位置，IRQ 编号及默认路由可能随启动改变。

|逻辑核|用户任务|中断与约束|
|---|---|---|
|7 / A76|预热、锁页、单线程 ONNX Runtime，FIFO 60，绝对时间唤醒|避免在此核执行变频操作|
|6 / A76|FIFO 50，100 Hz 单笔在途只读 PDB|与 CPU7 共享调频域|
|5 / A55|相机、预处理、异步推理及编码调度|不占用通信线程所在核|
|4 / A55|双麦录音、数字静音播放|UART7 IRQ 在此核，循环 DMA 完成另走控制器|
|3 / A55|ToF、UDP、SD 文件读写|网络发送的是生成载荷|
|0–2 / A55|系统与后台工作|DMA 控制器在 0，mmc1、VIN、ISP 在 1，TWI、G2D、GPU、NPU、VE2 在 2|

### 31 分钟复测

策略执行 1,860 秒，外设先启动、后退出，含收尾约 1,901 秒。8 个进程均返回 0，无提前退出。各设备按各自的计数和时间窗口统计，不能用 1,860 秒直接除全部帧数。[总表 `steady`][rig] · [策略循环][ort] · [统计实现][report] · [原始包][raw3] 中的 `steady/done.json`、`affinity.txt`、`dma.txt` 和各进程逐条记录可交叉核对。

|CPU7，单位 µs|平均|P50|P95|P99|P99.9|最大|
|---|---:|---:|---:|---:|---:|---:|
|计划释放到线程唤醒|5.205|5.316|6.255|7.185|13.811|124.258|
|计划释放到策略输出核对完成|116.425|110.954|151.851|192.920|300.878|514.682|

**1,860,000 拍，完成延迟 ≥1,000 µs 的有 0 拍。** 测量段无缺页，最大输出差约 4.77×10⁻⁷。输入为 64 组循环使用的仿真观测，动作输出只与参考比较。单次只读 IMU 往返中位就达 1.600 ms，无法在这条 1 ms 计算路径里逐拍同步等待读取。

|同时运行的任务|完整观测窗口的结果|
|---|---|
|实拍、缩放、推理与编码|55,980 帧，29.9546 FPS，序号缺口与 V4L2 错误标志均 0。G2D、VIP、VE2 各 55,980 次 IRQ，PVR 111,984 次。每帧有编码数据和非零推理周期，H.264 平均 3.994 Mbps|
|视觉两路完成|平均 40.20 ms，P50 40.16，P95 40.37，P99 41.63，P99.9 44.36，最大 47.02 ms。GPU 转换、NPU 硬件、后处理、编码分别平均 1.31、28.18、1.37、9.90 ms，存在重叠。共 134,385 个候选，NMS 保留 23,078 个|
|UART7|INFO 1 次、IMU 186,600 次。IMU 往返 P99 / P99.9 / 最大 1.663 / 1.702 / 3.702 ms。硬件 OE、软件丢弃、帧错、奇偶错、BREAK、CRC、超时均 0。调用进程占一核 0.262%|
|ToF 与音频|8×8 共 28,608 帧，15.070 Hz，序号无缺口。双声道 48 kHz S16_LE 采集到空设备并静音播放，日志中 0 次 xrun|
|Wi-Fi 与 SD|UDP 186,700 个不同序号均返回，0 乱序，619 个超过 25 ms。18,670 次 64 KiB 直接读，623 次 64 KiB 写入并同步|
|CPU、内存与温度|视觉进程占一核 23.47%，全机按 `/proc/stat` 排除 idle 与 iowait 后忙碌率 4.51%。NSI 总计中位 / P99 为 6.297 / 6.724 GB/s。五温区约每 0.5 秒采样，最高 80.358°C|

保留一个重要例外。运行中发生 **1 次 Wi-Fi SDIO 重调谐报错**，随后恢复，见[网络与存储](#网络与存储)。ISP 启动仍有告警。这里的零超期、零缺帧分别描述对应计数，不能解释成驱动无异常。可查[温度、周期、视觉和串口时序图][timeline]。

### 可比的对照与失败记录

- [CAM2 前期并发][live-rig]的 `full` 组用 120 秒浮点递推，完成 P99.9 为 14.07 µs。`policy` 组换成真实策略模型的模拟输入及 SD 直读，60,000 拍无超期，P99.9 / 最大为 367.40 / 498.45 µs。该阶段用 NEON，输出止于张量摘要。首次与 SD 同时冷启动超过附加 5 秒等待，`timeout/policy.rt` 为空。预热后通过，具体阻塞点未捕获。[原始记录][raw2]
- [首轮长测 `soak`][partial] 以 1794/2002 MHz 起步，按温度三次降低上限。独立监督记录 81.479°C，主采样峰值 80.653°C。最后 1,093.7 秒在 1014/1196 MHz 仍有 29.955 FPS，成为复测选点依据。[分段数据][steps]
- `soak` 的 ToF 实际 15.0667 Hz，先采完 28,050 帧。监督程序在 1,860.268 秒将其正常退出误判为异常，打断策略文件写出。相机、UART、ToF 的完整行重叠 1,860.798 秒，但策略只有 860,103 拍可读，**整轮失败**。复测增加 ToF 余量并记录提前结束，保留完整任务和停测约束。原包中的 `soak/failed.txt` 与截断文件独立保留，未拼接样本。

## CPU 与实时调度

### 单核、缓存与共享负载

|CPU|默认 governor 与范围|L1 数据 + 指令 / L2|64 MiB memcpy|FP32 NEON 循环|
|---|---|---|---:|---:|
|0–5，Cortex-A55|ondemand，416–1794 MHz|32 + 32 / 128 KiB|2.92–3.21 GB/s|约 2.34 GFLOP/s|
|6–7，Cortex-A76|schedutil，416–2002 MHz|64 + 64 / 256 KiB|5.83–5.84 GB/s|约 8.8 GFLOP/s|

[逐核寄存器探针][cache]在八核均读到 1 MiB 统一 L3、64 B 行，HWCAP 有 ASIMD、FP16、点积及原子指令。sysfs 的共享掩码不能确定物理拓扑。表中吞吐只对应[该微基准][cpu-bench]。CPU6 的 32 KiB、512 KiB、8 MiB 随机依赖访问约 2.12、18.77、147.98 ns。多设备 `sustain` 并发时，8 MiB 访问增至约 260 ns，拷贝降至 3.73 GB/s。绑核不能隔离末级缓存和内存流量。[基础报告][base] · [原始包][raw1]中的 `cache.txt`、`cores.log`

### 调度延迟与调频位置

[周期扫频表][periods]覆盖 50–5000 Hz。下列 CPU7 的 1 kHz 测试锁页、每拍做 256 次浮点递推。**延迟列只到唤醒，超期列按完成判断**，与前述 ORT 工作量不同。普通 PREEMPT 的高分辨率绝对定时器可在 HZ=250 下工作，唤醒数字包含内核定时器、调度及返回用户态的综合影响。

|工况|拍数|唤醒 P99 / P99.9 / 最慢 µs|完成超期|
|---|---:|---:|---:|
|普通调度，默认调频|6,000|84.05 / 4784.50 / 5788.71|37|
|FIFO 60，默认调频|15,000|32.13 / 39.87 / 51.69|0|
|FIFO 60，performance|15,000|4.51 / 9.94 / 14.39|0|
|FIFO 60，SD 连续直读|15,000|1018.23 / 1054.10 / 1155.42|306|
|相同读盘整组重测|15,000|29.60 / 38.38 / 601.32|0|

另外 12 组读盘、IRQ 与休眠约束对照未重现首轮尖峰。5 kHz 下即使把七核负载限频并留出 CPU7，仍有 1/30,000 拍超期。高频空算不能作为控制频率或最坏执行时间保证。

为分离存储和变频，实验在大核域每 20.137 ms 交替请求 780、2002 MHz。用[内核通知记录][freq-probe]的 PRECHANGE/POSTCHANGE 和执行核，对齐 CPU7 每个计划到期点。每组 15,000 拍，沿用相同递推负载。[实验设计][delay] · [对齐结果][switching]

|发起变频的核|SD 直读|完成 ≥500 µs|完成 ≥1 ms|完成 P99.9 / 最慢 µs|
|---|---|---:|---:|---:|
|CPU6|无|0|0|31.37 / 92.91|
|CPU6|有|0|0|28.14 / 55.29|
|CPU7|无|399|12|995.04 / 1027.77|
|CPU7|有|386|9|985.81 / 1019.90|

CPU7 发起的 785 拍长尾全部落在本核变频窗口，21 次超期中 17 次降频、4 次升频。移到同频域 CPU6 后，两组仍分别有 2,417、2,373 拍在过渡期间到期，但均小于 500 µs。**发起核的位置本身足以影响确定性。** 默认 schedutil 读盘复测也观察到窗口外的 715.98 µs 长尾。早期 306 次超期没有同步追踪，无法逐次归因。控制线程应预热、锁页、使用绝对时限，分开设置用户线程与 IRQ 亲和性，并核对调频工作实际执行位置。

### PREEMPT_RT 的边界

原板未开 FTRACE 或 KPROBES。实验基于[指定公开 BSP 与构建脚本][rt-build]，在 6.6.98 上采用可应用的 6.6.99-rt58 补丁。公开源码与镜像构建时间不同，不能保证逐字一致。[原始构建清单][kernel]的 322 个模块后续补齐两个 TLV320AIC3x 模块，形成低开销 `6.6.98-rt58-duck-lab+` 和观测版 `6.6.98-rt58-duck-trace`，各 324 个同版本模块。离线核对 24 个已加载模块的依赖、四项 DT 覆盖层、U-Boot 头和 471 条 initramfs 归档。观测版另有 NO_HZ_FULL、RCU_NOCB_CPU、IRQSOFF、函数追踪及 [DMA 释放补丁][dma-fix]。

两套均**未在板上启动**。独立试启动脚本只在开发机构建。现板缺少已验证的早期失败自动回退及带外恢复链。不能假设 RT 会缩短延迟，或直接沿用普通内核的模块、锁语义、DMA 回调和中断线程优先级。详见[平台分析][platform]、[恢复条件][repro3]及[原始包][raw3]内 `rt-release.txt`、`rt-trace.txt`。

## UART7 与 PDB

### 三种时间尺度

|来源|含义|可用的设计依据|
|---|---|---|
|[PDB 既有测量](measurements/pdb/README.md)|STM32 发布六轴约 997 Hz、融合约 498 Hz|主机按自己的节拍取得最新值，设备发布率不能代替主机更新率|
|主线 [Periodic][main-periodic] 与 [Gateway](GATEWAY.md)|ARM 每 10 ms 调度一次 EXCHANGE，独立线程尝试绑定 CPU7、FIFO 20，错过完整时隙则跳过|现有调度与实验 CPU6 的 FIFO 50 只读客户端不同|
|实验 ORT|CPU7 每 1 ms 处理模拟输入|可评估本地计算预算，未覆盖真实观测到执行器的闭环|

主线已有独立的 **15 台空载台架 EXCHANGE** 基线。封版记录 `6b6549b` 的 500 拍包含 15 个位置目标、每台 6 B 高频反馈、每拍两台轮换 9 B 低频反馈和 108 B IMU。实测 100.000 Hz，提交到合法完成帧解码的平均 / P99 / 最大为 8.049 / 8.109 / 8.146 ms，最小内部余量 1.848 ms。另有约 9 ms 应用计算跨拍并行，不能把这 9 ms 当作本拍反馈到下拍目标的可用时间。见[逐拍数据](measurements/pdb/pdb.csv)和[异步调度记录](measurements/orangepi/README.md)。这套历史台架使用主线通信路径，未验证实验 RX DMA 承载舵机事务。

### 线速、接收与失效机制

[主线模块][main-driver]独占 `7080000.uart`，PL2/PL3 经 HAT 接 PDB。一次写入对应一个不超过 288 B 的 TX DMA 描述符。RX 由硬件 FIFO 水位和字符超时中断推进，进入 4 KiB 软件 kfifo，再由 poll/read 取走。TX 回调只归还发送缓冲，授权交接以序号、状态和 CRC 等校验通过的完整回复为准。未收到合法完成帧时按[总线授权规则](GATEWAY.md#授权与事务边界)处理，不能盲目重发。

- **时钟**　按运行时 R-APBS1 的 200 MHz / 12、UART 16 倍采样和除数 1 推算约 1.041667 Mbps，相对标称 1 Mbps 快 4.17%。改 /13 为 0.961538 Mbps。16 MHz 内部源精度声明不足，独立 16 MHz PLL 不在可选父源中，共享 R-APBS1 还涉及 R-TWI、PMIC 等设备，实验未切换。没有线端位宽、DE 换向和末停止位的仪器测量。[时钟与 BSP 分析][platform]
- **可复现证据**　主线 overruns 混计硬件 OE 和软件溢出。[实验模块][rx-driver]分拆计数并保存时间窗。动态调频、CPU6 同核收发、1/4 FIFO 的 `fifo16` 在第 4 笔仅收 120 B，OE +1、软件丢弃 0。从 TX 发起后 17.417 µs 开始 2002→780 MHz 切换，40 µs 探针间隙达 1027.712 µs，约 1034.67 µs 发现 OE。1/2 FIFO 同样失败。64 B 硬件 FIFO 在 1 Mbps 8N1 下约容纳 640 µs，积到 16 B 后只剩约 480 µs。增大软件队列无助于这个窗口。[串口逐组统计][serial]
- **因果边界**　保持 CPU6 调用，把 RX IRQ 移到 CPU4 或 CPU7，探针仍见约 1.05 ms 间隙，但分别完成 1,000、800 次 IMU。仅限制深睡或仅固定小核仍会丢包。[旧驱动对照][uart-old]和上述变频实验支持本核服务延迟导致硬件 FIFO 溢出的解释。BSP CPU PLL 更新中的关中断锁和锁存轮询是源码线索。约 3 ms 通知窗口还含调压等工作，未逐指令定位关中断时长。

[早期只读记录][imu]中，单独提高读线程优先级并绑 CPU7，在 500 Hz 下只收到 73 个完整 IMU 回复，序号 75 停止。改成 IRQ 在 CPU6、读线程在 CPU7、performance 并关闭 BUSY 探测，500 Hz 连续 2,000 笔通过，P99 为 1.688 ms，不设发送间隔约 608 Hz。多项条件同时变化，不能只归功于绑核。另一次实拍并发的 `little` 组在第 3 个 PDB 序号缺少完整回复，视频收齐也未计作联合通过。[实拍失败记录][live]

### 哪些帧适合 DMA

[只读探针][serial-impl]每组先发 1 次 INFO，下表次数和往返统计只计随后成功的 IMU。前四组均为独立短测。

|实验接收方式|条件|IMU 次数|P99 / 最慢 ms|
|---|---|---:|---:|
|单次定长 DMA|动态，100 Hz|2,000|1.825 / 2.624|
|BMODE 循环 DMA|动态，100 Hz|2,000|1.759 / 2.381|
|单次定长 DMA|performance，500 Hz|3,000|1.652 / 1.704|
|BMODE 循环 DMA|performance，500 Hz|3,000|1.648 / 1.669|
|BMODE 循环 DMA|`steady` 联合负载，100 Hz|186,600|1.663 / 3.702|

早期轮询 DMA residue 在 INFO 超时。普通循环 DMA 约 947 µs 就通知，开头读到重复的 `D5 D5 52 52`。对照 BSP 启用 BMODE 后得到 `D5 52 06 01`，先收 33 B INFO，再用 16 槽、每槽 134 B 的环逐包接收。完成通知走 DMA 控制器 IRQ。原 BSP 释放通道后仍保留扩展描述符指针，实验驱动按提供者生命周期分配，反复加载有小额驻留成本。仅 RT 观测版包含清理补丁。

[开发机编解码模拟][wire]覆盖八类回复和全部 65,536 个序号。正常 IMU 为 134 B，无附加数据的错误帧可短至 26 B。反相 COBS 遇到连续 254 个非 FF 字节会改变线长，15 路 6 B 快速字段的模拟 EXCHANGE 为 289–290 B，15 B 字段为 424–425 B。固定槽收到短包再继续收会有跨帧拼接风险。**当前变长路径优先保留 IRQ 与协议分帧**，任何 DMA 替代都要覆盖长度、错误短帧、超时后重新同步和授权边界。模拟结果在[原始包][raw3]的 `wire.csv`。

## E902 与系统管理

[主线 E902 文档](E902.md)详述加载器、恢复和 UART 中断台架。E902 为 RV32EMC，约 200 MHz，MTIME 约 26 MHz。已验证的 SRAM 试验区共 32 KiB，24 KiB 给代码与栈、8 KiB 共享。Linux 通过受控映射、发布序号和屏障交接数据，消息箱只负责通知。裸机通过 CLIC、绝对定时和 WFI 工作。该镜像没有可直接用的厂商 remoteproc / RPMsg 端点。

- **短时实机**　独立[定时与 IPC 固件][ipc-fw]不操作 UART 或 DMA。约 328 ms 内记录 3,277 次 10 kHz 中断，ISR 读取 MTIME 时最晚 13 tick，约 0.50 µs。5 种载荷各 1,000 次校验往返，空载荷中位 / P99 为 8.83 / 11.30 µs，单向 256 B 时为 26.42 / 35.07 µs，3,072 B 的双向有效吞吐约 30.04 MB/s。[IPC 表][ipc] · [计时端][ipc-host]。不能外推长时抖动或引脚时序。
- **离线**　[新调度器][scp]使用双向各 32 槽 SPSC、64 B 记录和绝对时限跳拍。宿主双线程验证 100 万次往返，QEMU 用户态覆盖 10 万次调度计算及回绕、背压、错误注入。未在 E902 上运行新版本。[模拟记录][raw3]见 `scp.txt`。
- **正式选择**　保留 SCP。SRAM 字符串与 BSP 固件调用提示唤醒、复位、PMIC、DDR 待机与 DFS 等依赖，未证明每次调用的实际归属。恢复 SCP 后可重启不代表撤下 SCP 时保护仍完整。尚缺可审计的共存入口、时钟与中断归属、跨核一致性和失效恢复保障。RTOS、外设接管及长期独立控制均未验，Linux 还在使用音频、I²C 等 DMA 通道。

## GPU 计算与共享内存

PowerVR BXM-4-64 MC1，驱动 24.2@6603887。枚举出 OpenCL 3.0、Vulkan 1.3.277、OpenGL ES 3.2，GPU devfreq 列出 400–1008 MHz。短命令不能靠低频 sysfs 采样推断瞬时频率。首轮曾做无头 GLES 渲染、Vulkan 缓冲填充和 CL 计算，后续已经用[同源算子][kernels]和[主机执行器][bench]实际运行三种计算后端。版本与格式枚举见[原始包][raw3]的 `cl.txt`、`egl.txt`、`vk.txt`、`extensions.txt`。

### 算子选择看总时间

[计算矩阵][compute]中 512×512、单次提交、GPU 工作组 128 的耗时中位数，单位 ms。CPU 为单核 NEON 原生内存，GPU 列为**提交至等待完成 / 含上传和读回的总耗时**，不含编译。总时间按每次相加后取中位。每组预热后采 5 次，首个正式输出做全元素核验。64²、256² 各采 8 次，短组不适合推断罕见长尾。

|相同输入和操作|A55|A76|OpenCL|Vulkan Compute|GLES Compute|
|---|---:|---:|---:|---:|---:|
|FP32，float4，每元素 256 次 FMA|58.80|16.21|2.36 / 4.21|6.06 / 7.47|3.39 / 4.82|
|UINT32，128 步乘加|42.79|30.82|1.41 / 3.57|2.42 / 3.97|4.56 / 5.99|
|Sobel 3×3 梯度|1.77|0.53|3.51 / 5.63|2.15 / 3.53|4.72 / 6.13|
|9×9 保边均值|25.40|7.15|49.75 / 53.85|24.95 / 26.84|18.18 / 19.75|

- **算术密度**　上述 CL FP32 在数据驻留时按每次 FMA 两个运算折算 56.95 GFLOP/s，换成标量约 11.14 ms。Vulkan 改 32 线程后约 4.16 ms。[早期 CL 测试][compute-old]为 24.13 GFLOP/s，读回 2 MiB 约 15.58 ms。输入、向量化、批量和传输方式不同，均不代表硬件峰值。UINT32 的 CPU 实现有单条依赖链。
- **访问模式**　Sobel 按行、按列重排、共享 18×18 tile 在 Vulkan 分别为 2.15、3.26、2.38 ms。分块把 GLES 从 4.72 降到 2.39 ms，CL 却从 3.51 增至 6.39 ms，不能跨后端照搬。局部存储枚举为 4 KiB，未测实际寄存器压力。
- **应用对照**　[128 维合成描述子匹配][matching]考察 128–1024 个特征。1024×1024 时，CPU6 提交的 CL 包括上传和索引读回为 71.07 ms，转置输入并局部归约后为 64.37 ms。单核 A76 约 11.24 ms，A55 约 61.14 ms。每轮另行校验全矩阵和索引。此实现适合留给 NEON，不能外推到实拍跟踪精度。
- **多队列**　两个进程同时跑 CL 和 Vulkan，512²、float4、128 线程、每批四遍时，CL 平均到每遍的等待中位从 2.82 增至 5.65 ms，Vulkan 约 5.96 ms。未保证每组精确重叠，不能叠加两套 API 的峰值。GPU 与 NPU 也共享内存带宽，见[总线对照](#内存与热约束)。

### FP16 必须核对舍入

Vulkan 的双路 FP16 在本递推中通过数值检查，512² 单次等待约 21.50 ms，A76 约 16.21 ms。GLES 只验证 FP32 和整数，不能把 mediump 计作已证实的 FP16。

CL 报告 `HALF_FP_CONFIG=0x26`，包含最近舍入与 FMA。原生 half2 的 256 步递推对逐步最近偶数参考最大差 **0.137695**，关闭优化后仍失败。三个规模、两种批量都与逐步向零参考相符，此结论仅限该表达式。显式 `convert_half2_rte` 仍差 0.027344。用 FP32 FMA 加整数尾数舍入可在本组正值且无次正规数的范围内做到零差，但单次等待约 42.59 ms，不能计作原生 FP16 吞吐。查[数值复核][recheck]和[计算表][compute]的 `bench-cl6`、`repeat`、`noopt`、`rtz`、`rte`、`bits`，保留失败组的精度和耗时。

### 区分句柄、可见性和正确结果

[互操作探针][interop]在 system、reserved 两种 heap 上做可校验图案。[详细结论][vision]及[原始包][raw3]的 `dma-*`、`display-*`、`vk-*` 保留独立返回码和数据。

|路径|实际验证|采用边界|
|---|---|---|
|DRM PRIME|renderD128 导入 EINVAL，card0 可导入再导出，别名写入原 fd 可见|显示节点别名不证明渲染节点可消费|
|EGLImage → GLES 计算|256² ABGR8888，pitch 1024，NV12/NV21 同 fd 两面，偏移 0/65536、pitch 256。非中性色度、BT.601 窄范围，每组 65,536 像素，RGB 精确，YUV 每通道容差 4，越界 0|线性布局实机通过，未覆盖双 fd、压缩 modifier 或任意 stride|
|CL ARM / KHR DMA-BUF|导入及命令完成均报成功，原映射 65,536 个字全部不符。独立观察内核确认 GPU 在修改前已读到错误输入，自身变换却一致。ARM 主机一致性选项返回 −64|当前不可用，不能仅归因于最后一次 CPU 读回|
|EGLImage → CL|两种 heap 上的隔离探针均以 SIGSEGV 退出|不纳入候选链路|
|Vulkan storage buffer|常规主机映射、两种 heap 导入、Vulkan 导出 fd 再映射均通过三轮变化图案逐字核验，导入要求 4096 B 对齐|查询结果 `externalMemoryFeatures=0`，`compatibleHandleTypes=0x200`。仅列为该镜像上实测可用，不能推定跨驱动兼容|

[缓冲实现][vkc]检查长度、对齐和内存类型，用 FOREIGN 所有权屏障并等待队列完成，CPU 映射访问配合 DMA_BUF_IOCTL_SYNC。真实图像还核对颜色、输出变化和编码关键帧。**能确认应用层复用了 fd，省去相应的 CPU 整帧搬运。** 缩放、转换、合成仍写新数据，IOMMU 映射与同步有成本，未排除闭源驱动内部复制或回退，也未验证贯穿全部引擎的异步 fence 链。

## NPU 部署与排队

### 模型、数据类型和测量边界

实机为单设备单核，运行在 852 MHz，另列 492 MHz 档。vipcore 日志为 2.0.3.5，用户库为 2.0.3.2，使用 libNBGlinker、libVIPhal 和 VIPLite。已验证的[转换链][convert]为 ONNX → ACUITY 6.30.22 / Pegasus 导入 → 浮点导出或用样本量化 → Vivante IDE 5.11.0，目标 `VIP9000NANODI_PLUS_PID0X1000003B` → NBG `.nb`。板端[执行器][vip]配置输入输出、缓存维护、提交与等待，用硬件周期、IRQ 和结果同时核验。已覆盖含卷积、池化、Gemm、ELU 等图组合，可能发生算子融合，不能把整图成功当作逐算子覆盖。未实测理论 TOPS 对应的峰值，选型依据为相同图的误差、总时间和排队分布。

[单模型数据][nets]中 `alpha_stand` 为 61 入、14 出，performance 下每组 1,024 次，64 组独立均匀模拟输入循环复用。CPU 计 ORT Run，VIP 计同步调用，输入打包、输出失效和比较另列。误差相对 x86 ORT，不能用于评估动作质量或 14 输出到 15 个关节的映射。

|后端|调用均值 / P99 µs|平均绝对误差|进程 CPU，单核为 100%|
|---|---:|---:|---:|
|A55 单线程|221.48 / 451.85|<0.000001|约 100%|
|A76 单线程|78.70 / 124.11|<0.000001|约 100%|
|两颗 A76|60.94 / 85.30|<0.000001|约 199%|
|VIP FP16|247.87 / 273.92|0.001060|3.8%|
|VIP INT16|102.32 / 131.06|0.000838|9.0%|
|VIP UINT8|81.29 / 110.28|0.116895|10.9%|

首轮只取 1 条校准样本时，INT16 和 UINT8 误差分别约 1.079、1.307。上表采用 48 条。INT16 是量化目标，站立模型输入仍为 FP16，输出为定点 INT16。验证的是**无符号 UINT8** 非对称量化，不能推广到有符号 INT8 或任意模型。

- 小型随机权重 MLP / CNN 在 A76 单线程均值 6.22 / 39.43 µs，相应 VIP INT16 MLP / UINT8 CNN 为 49.20 / 52.54 µs。公开分类样例中 LeNet、ResNet50 硬件时间约 81 µs、8.154 ms。YOLOv5 固定 640² 输入约 27.4 ms、36.4 FPS，不含采集、预处理和 NMS。[基础报告][base]
- [梯度网络][edges]将 1/255 缩放折入首层，160² 输入、158² 输出，各 128 次。UINT8、INT16、FP16 设备平均时间从 47.0、98.9、6383.9 µs 降至 45.0、82.5、4740.7 µs。UINT8 输出失效、转换和逐点校验却平均花 1.22 ms。整套验证吞吐约 691 FPS，而 CPU6 FP32 约 2565 FPS。下游如果只要少量特征，应尽量减少大张量读回。

### 排队比单次速度更影响时限

[同一 NPU 上的竞争试验][queue]把 INT16 站立网络目标设为 100 Hz，持续 8 秒，另一个进程提交 YOLOv5。[`queue-*-stand` 数据][nets]中，单跑、检测限 10 FPS、限 30 FPS、不限速时，策略调用超过 10 ms 的次数依次为 **0/801、80/801、241/800、291/291**。这里比较单次调用，未计上游采样和下游总线等待。异步 trigger 后立即 wait 也不能证明多张图真正并行。

另一组 YOLO 与 UINT8 梯度网络共 472 次 VIP IRQ，对应 254 和 218 次调用。小图设备平均约 115 µs，但调用中位从独跑 71.8 µs 升至 24.76 ms，目标 50 Hz 仅得到 36.24 Hz。感知可以用有界队列、按帧调度，小策略优先留一颗 A76，避免把其时限绑定到视觉网络的排队状态。

## 实拍视觉流水线

### 帧的去向与所有权

图中实线为 `steady` 路径，虚线为另行通过短测的路径。各框是处理阶段，箭头表示数据依赖。ToF 和视频共用主机时间轴，尚无几何配准。

```mermaid
flowchart TD
  A["CAM2 IMX219"] --> B["MIPI CSI / TDM / ISP0 / scaler.8"]
  B --> C["VIN video8 · 1080p NV12 · 5 个导出缓冲"]
  C --> D["G2D · 640×360 NV12"]
  D --> E["Vulkan · 颜色转换与平面排列"]
  D -.-> F["CPU NEON · 同一转换"]
  E --> G["640×640 RGB · VIPLite 导入同一张量 fd"]
  F -.-> G
  G --> H["YOLOv5 · 异步推理"]
  H --> I["CPU · 检测头解码和 NMS"]
  C --> J["CedarC / VE2 · H.264"]
  C -.-> K["Vulkan · 合成另一张 NV12 图"]
  L["ToF · 8×8 诊断格"] -.-> K
  K -.-> M["CedarC / VE2 · H.264 或 H.265"]
```

1. [采集端][vin]从 V4L2 出队，通过 EXPBUF 导出 DMA-BUF。同一帧可用于缩放及编码。[CedarC 路径][encode]按 VE IOMMU 映射传递 Y、UV 地址，编码消费结束才重新排队。
2. [预处理][detect]由 G2D 写缩放缓冲，[计算着色器][planar]或 NEON 把 BT.601 窄范围 NV12 转成 RGB 三平面，640×640 张量上下各 140 行预填 114。VIPLite 用同一张量 fd。`steady` 在第 12 帧及每 300 帧对照转换，共 187 次，最大差 0。尚未做色卡标定。
3. G2D 可在前一帧推理期间先工作，覆盖网络输入前等待上次任务完成。每次最多一笔 VIP 任务，等待线程处理输出缓存失效和 [NMS][nms]，主线程可编码。按帧序号关联两个完成时间。跨帧重叠使约 40 ms 的单帧延迟与约 33.4 ms 的输出间隔同时成立。
4. CPU 解码三个检测头，同类 NMS 的置信度门槛 0.25、IoU 门槛 0.45。镜像公开狗样图 35 个候选留下狗、卡车和自行车各一。这个检查验证输出语义，不代表机器人视角的准确率或跟踪能力。

### 路径选择与负载代价

[早期实拍对照][live-video]按驱动时间戳计算稳态 FPS 和延迟，跳过前 12 个输出，序号缺口查全程。下表的网络阶段止于输出摘要，**不含完整 NMS**。

|路径|输出数 / 序号缺口|FPS|完成 P99 ms|
|---|---:|---:|---:|
|1080p 仅 H.264|180 / 0|29.95|8.13|
|1080p 编码与 YOLO 逐帧等完|180 / 17|27.19|109.78|
|1080p 编码与 YOLO 跨帧重叠|240 / 0|29.95|41.72|
|720p G2D + 显式读写 CL，再编码与推理|140 / 10|27.77|133.72|
|720p G2D + NEON，再编码与推理|240 / 0|29.95|33.81|

引入真实后处理后，CPU5 上初版 H.264 后处理约 3.73 ms，端到端 P99 为 89.85 ms，改用缓存输出并显式失效后约 1.12 ms 和 42.08 ms。场景和候选数量有变化，无法把全部改善归给缓存。[逐组视频数据][video3]

[后续联合短测][rig]各含 840 帧、22,000 拍模拟策略和 2,800 次 IMU，均约 29.95 FPS，无相机序号缺口、策略超期或 xrun。除动态组外，两簇为 1794/2002 MHz。动态组还采用默认 workqueue 和休眠策略。不能用这五组微小差异推导唯一最佳配置。

|调度与预处理|视频 P99 ms|视觉进程 CPU|UART P99 ms|NSI 总计中位 GB/s|
|---|---:|---:|---:|---:|
|CPU5，Vulkan，动态|47.90|26.09%|1.954|6.345|
|CPU5，Vulkan，H.264|43.86|20.79%|1.657|6.291|
|CPU6 与通信共用，Vulkan，H.264|42.26|11.18%|1.883|6.352|
|CPU5，NEON，H.264|42.20|22.97%|1.655|6.338|
|CPU5，Vulkan，H.265|42.61|19.47%|1.654|6.295|

CPU6 调度视觉时进程更省 CPU 时间，通信 P99 却比 CPU5 调度时高约 226 µs。长测选 CPU5 保留通信余量。只要颜色转换时，NEON 已足够，需要把更多 CPU 时间让给其他服务或做编码前叠加时，Vulkan 有实际价值。

### 容易误判的成功条件

- **相机与 ISP**　早期两路无法读取传感器 ID，延长初始化也失败。重新接好 CAM2 后 `imx219_2` 沿 MIPI、CSI、TDM、ISP0 到 `/dev/video8`，空置 CAM1 的错误不能替代 CAM2 判断。MCLK2 为 24 MHz，CSI 与 ISP 为 324 MHz。实采 1080p、720p NV12 和 VGA NV21。申请 3280×2464 返回 1080p，请求 60 FPS 仍约 30。暗光只设置 S_PARM 时曝光约 90–100 ms，实测 11.11 FPS。配合 AWIspApi `ispSetFpsRanage(30)` 后约 30 ms，增益上升、噪声代价随光照而变。OTP、TDM、翻转和底层帧率接口有告警，启动时有 AEWB 统计跳过，不能承诺任意场景锁帧。[实拍记录][live]
- **布局与绿边**　该单缓冲 NV12 分配 3,133,440 B，有效图像 3,110,400 B，UV 从 Y 后 1920×1080 B 开始。按 1088 对齐高度计算会偏后 15,360 B，导致色度整体移位和底部 16 行发绿。只裁底边不能纠正前者。[作者采集程序补丁][green]记录了当时的修正，未移入主线。长测最初 4 帧仍有色度尾部零值，最高 15.71%，第 5 帧起未再出现。换格式或驱动要重新确认平面布局。
- **G2D 与编码**　G2D 未设 `bbuff` 时 ioctl 成功却全黑，修正后另有旋转约 1.17 ms、28×28 亮度直送 VIP 的合成对照。[首轮记录][base]中 OMX 非限速合成源 H.264 的 720p / 1080p / 2160p 墙钟约 110 / 53 / 13 FPS，1080p HEVC 约 53 FPS。EOS 曾少 1–2 帧，720p 在 EOS 前留 150 ms 后三种编码各收齐 120 帧。应按输出计数排空，不能把此等待值当成通用规则。[编码与解码表][video1]
- **码流有效性**　实拍 AVC 初版 Main 参数有硬件中断但解码报错，改用 High、Level 5.1、`nFrameNumInGroup=1` 等组合后验证通过。长测核对逐帧字节数、IRQ 和最后一个 IDR 的 libavcodec 解码，未逐帧解码全部 P 帧，也未验证实时网络播放器。H.265 和 GPU 叠加只完成短测。

## 外设与共享资源

### ToF 与视频时间关联

[VL53L5CX 记录][tof]来自 I²C2 400 kHz、地址 0x29，ID F0 02。ST ULD 初始化装载易失固件约 2.22 秒。连续模式 8×8 约 15.08 Hz，平均读出 5.80 ms，4×4 约 60.28 Hz，2.55 ms。自主模式两档约 10.25、29.38 Hz。约 0.5 ms 间隔轮询就绪，未确认独立 INT 线。长测读出 P99 6.015 ms，最大就绪间隔 71.277 ms，status=5 的格点占 83.70%，不能用无跳帧来证明每格有效。

[叠加实现][overlay]选择相机时间戳之前最近一次已读完的深度帧，只将 status=5 且距离为正的格点映射到左上角 256² 亮度块。初版丢弃了比相机帧稍晚的样本，抽检年龄最高约 525 / 792 ms。用 MSG_PEEK 留给下一帧后，AVC / HEVC 各 180 帧，最大年龄分别 66.218 / 67.149 ms，均无缺帧。解码关键帧 64 个格心亮度最大差均为 1。[叠加数据][video3]证明时间关联和显示路径，曝光、测距积分、不同设备时钟及相机内外参仍未对齐，不能据此把距离投影到目标框。

### 音频

TLV320AIC3104 在 I²C2 的 0x18，I²S0 使用双向 DMA，ALSA 卡 1 对应模拟音频，卡 0 为 HDMI。双路 S16_LE 在 16、44.1、48、96 kHz 及 48 kHz S24_LE 有短录验证。镜像提供增益、AGC、ADC HPF 与混音路由。串行写播放管道曾造成约 199–224 ms overrun，改用并行录放后短测通过。长测 period 512 帧、buffer 4096 帧，检验的是连续性。[首轮音频][base] · [联合脚本][runner]

[声学试验][echo]每次播放约 1.6 秒低幅已知信号。48 kHz、四个 period 缓冲，period 为 128 / 256 帧时，参考相关峰约 36.9 / 41.2 ms，含软件启动与声路。左右差约 1 样本，短窗口内峰位无漂移。做过 GCC-PHAT、延迟求和与差分，未用已知角度、麦距和双讲条件验收定位或波束成形。

[衰减数据][audio]用带限并降至 16 kHz 的信号比较后半段残差。合成双径下 SpeexDSP 512 抽头和 NLMS 128 抽头分别降低 28.77、38.32 dB。实际 128 帧组两路分别只有 0.136 / 0.177 dB 和 0.688 / 4.24 dB。前者约占一核 0.46%，Python NLMS 约 14%。总残差包含环境噪声，暂不把结果当作已可用的回声消除。

### 网络与存储

- **Wi-Fi**　AIC8800、5 GHz、关闭省电，早期单连接 TCP 6 秒板发 / 板收约 145.9 / 174.4 Mbps。[早期 UDP][udp]按 25 ms 等待统计，超时包含迟到回复。长测使用[固定节拍回显][traffic]，每秒 100 个 1,400 B 包。RTT 中位 / P99 / P99.9 / 最慢为 1.904 / 13.212 / 46.562 / 376.340 ms。53 个超过 100 ms，去掉首分钟仍有 222.66 ms 峰值。全部收齐不代表按时交付，且未用相机码流做网络压力源。
- **SDIO 与蓝牙**　`4021000.sdmmc` 对应 Wi-Fi 的 mmc2，系统 SD 在 `4020000.sdmmc` 的 mmc1。长测一次 `wait dma hold bit clear timeout` 与 CMD19 重新调谐重叠，随后选出相位、链路在线。监测器对这一特定错误仅允许单次记录后继续，重复、掉线或其他高等级错误仍停测。最慢 UDP 在此之前，不能归为同一原因。旧 hcitool 被动扫描设置失败。BlueZ 扩展发现记录 165 个广播事件，前、中、后各 20 秒均收到 2,000 个回包，P99 为 29.57 / 48.85 / 28.80 ms。无线环境波动大，未验证手柄延迟或蓝牙音频。[共存对照][radio] · [监测逻辑][monitor]
- **存储**　SD 高速 50 MHz、4 bit。[独立 128 MiB 文件测试][disk]顺读 22.56–23.03 MiB/s，4 KiB 随机读 2030–2252 IOPS。首组顺写含同步 15.01 MiB/s，最慢单次写 519.53 ms。长测每 100 ms 直读一次，P99 / 最大 3.509 / 8.267 ms，每 3 秒写入并同步一次，10.855 / 148.616 ms。早期 journal 有异常提示，轮转后及结束时当前文件校验通过，尚无对应块错误证明根因。不要让同步落盘阻塞周期线程。[原始包][raw3]见 `disk-write.log`、`sdio.txt` 和 `restored.txt`。

### 内存与热约束

NSI 按 BSP 的 KiB / 100 ms 折算十进制带宽。`steady` 约每半秒采 100 ms 窗口。NPU、VE2、G2D、CSI、GPU 端口中位分别约 5579、311、104、93、33 MB/s。DMA 控制器同时服务串口、I²S、TWI。[早期独立并发][bandwidth]的 YOLO 单跑总计 7.54 GB/s，叠加 GPU、G2D 小图网络和视频后约 8.44 GB/s，YOLO 调用均值从 27.40 增至 29.44 ms。两组工作量不同，无法单独扣出 GPU 对 NPU 的干扰，端口流量也不能当成可用 DDR 峰值。

[热记录][thermal]中八核不限频满载 25.764 秒达到 82.187°C，触发自设停止线，未完成的周期文件为空。两簇限 1.404 GHz 的同类试验运行约 51 秒，峰值 65.162°C。31 分钟复测即使限制到 1014/1196 MHz，距 82°C 也只剩 **1.642°C**。这条线属于实验监督阈值，不等于芯片温限。不能从忙碌率或频率推算瓦数、电池续航、自然降频点或封壳后的持续能力。

板上还枚举到 GPIO 控制器、三组各十通道 PWM、UHID/HIDP 等资源。该镜像下未见 SPI master 或 spidev。节点存在与否不足以判定 HAT 引脚可用性、实际波形或复用冲突，未驱动这些扩展接口。[资源清单][inventory]

## 架构选择与未决边界

|需求|有证据支持的起点|改变方案前要回答的问题|
|---|---|---|
|确定性控制|A76 跑预热的小策略，独立 I/O 线程发布带序号和时间戳的最新完整快照，PDB 处理本地采样及授权内事务|主线 CPU7 已有 I/O 线程。若改用长测布局，需一起调整线程与 IRQ 归属，并重新核对反馈年龄、错过时隙策略和执行器时限|
|可变长度通信|保留 TX DMA、RX IRQ 和协议完成检查。只对有明确长度和异常退出语义的流评估 RX DMA|线端时钟容差、方向切换、错误短帧和跨帧恢复能否覆盖实际线束和完整事务|
|持续视觉|ISP 处理成像，G2D 缩放，按复制与等待成本选 NEON 或 GPU，VIP 负责整帧检测，VE2 编码|换驱动或布局后需核对图案、颜色、同步和解码。增加网络时需重新评估排队与帧龄|
|外设和后台工作|优先用 A55 承担音频、ToF、网络、异步日志，以有界缓冲隔离背压|几何、声学、真实网络时限及存储突发是否满足应用，传感器原始观测按 [PDB 文档](PDB.md)解释|
|平台替换与寿命周期|优先保留现有 PREEMPT 和 SCP，按实际负载选择频率与核分配|RT 缺少启动和回退实证，E902 缺少管理功能共存条件，成品仍缺带载、供电、散热和闭环验证|

这些选择是后续重构的比较基准。若控制模型、外设或功耗目标改变，允许重新分工。比较时同时报告输出正确性、实际更新频率、尾延迟和热条件，避免用孤立峰值或短测零错误代替系统验收。

## 证据索引

永久链接按记录产生时的提交固定。原始包是筛选后的数值、退出码和诊断记录，未将私人音视频、实验程序或构建产物复制到主线。

|归档版本|阅读入口|原始证据与统计口径|
|---|---|---|
|[`46c68af328ef39eaef92b7fbf31d9aafc33763c7`][rev1]|[平台基础测量][base] · [CAM2 实拍][live] · [复现手册][repro1]|[基础包][raw1] 353 项，[实拍包][raw2] 134 项。对应[基础统计][analysis]和[实拍统计][live-analysis]。失败样本包括 `rt-cpu-7-1000-1-1.csv`、`timeout/policy.rt`|
|[`dbba2c4f76ad87997324c91b320b77bd899dff28`][rev3]|[联合负载][deep] · [UART / RT / E902][platform] · [视觉与计算][vision] · [复现与恢复][repro3]|[深度包][raw3] 550 项。`steady/` 为完整复测，`soak/` 为中断组，`fifo16.uart`、`opp-*.events.csv`、`*.code` 保留故障依据。见[归档统计][report]|

主线使用说明与专项记录继续由 [Orange Pi](ORANGEPI.md)、[E902](E902.md)、[PDB](PDB.md)、[Gateway](GATEWAY.md)、[机械测量](measurements/mechanical/README.md)、[主机时序](measurements/orangepi/README.md)和 [PDB 验收](measurements/pdb/README.md)维护。

[main]: https://github.com/BGzEroll/DuckBuddy/tree/88ee2c0c55e62839c2e0cbdc2b286ab50e09e817
[rev1]: https://github.com/BGzEroll/DuckBuddy/tree/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab
[rev3]: https://github.com/BGzEroll/DuckBuddy/tree/dbba2c4f76ad87997324c91b320b77bd899dff28/lab
[main-driver]: https://github.com/BGzEroll/DuckBuddy/blob/88ee2c0c55e62839c2e0cbdc2b286ab50e09e817/code/orangepi/driver/pdb_uart.c
[main-periodic]: https://github.com/BGzEroll/DuckBuddy/blob/88ee2c0c55e62839c2e0cbdc2b286ab50e09e817/code/orangepi/io/periodic.cpp
[base]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/README.md
[repro1]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/REPRODUCE.md
[analysis]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/analyze.py
[live]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/live/README.md
[live-analysis]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/live/report.py
[green]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/live/duckcam.patch
[cache]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/cache/duck_cache.c
[cpu-bench]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/bench.c
[rt-build]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/rt.sh
[ipc-fw]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/e902/firmware.cpp
[ipc-host]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/e902/client.cpp
[convert]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/convert.sh
[vip]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/vip.cpp
[queue]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/queue_test.py
[inventory]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/inventory.txt
[resources]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/resources.txt
[raw1]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/raw.tar.xz
[raw2]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/cam2/raw.tar.xz
[periods]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/rt.csv
[kernel]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/kernel.txt
[ipc]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/ipc.csv
[compute-old]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/compute.csv
[nets]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/nets.csv
[video1]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/video.csv
[tof]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/tof.csv
[imu]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/imu.csv
[udp]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/udp.csv
[bandwidth]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/bandwidth.csv
[thermal]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/thermal.csv
[live-rig]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/cam2/rig.csv
[uart-old]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/cam2/uart.csv
[live-video]: https://github.com/BGzEroll/DuckBuddy/blob/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab/results/cam2/video.csv
[rx-driver]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/code/orangepi/driver/pdb_uart.c
[ort]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/ort.cpp
[vin]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/vin.c
[encode]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/live/encode.c
[detect]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/live/detect.c
[monitor]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/suite.py
[deep]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/README.md
[repro3]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/REPRODUCE.md
[vision]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/VISION.md
[platform]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/PLATFORM.md
[runner]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/runner.py
[report]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/report.py
[freq-probe]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/dvfs/duck_freq.c
[delay]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/delay.py
[dma-fix]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/trace_dma.patch
[serial-impl]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/serial.cpp
[wire]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/wire.cpp
[scp]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/scp/tick.cpp
[kernels]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/gpu/kernels.py
[bench]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/gpu/bench.c
[recheck]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/gpu/recheck.py
[interop]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/gpu/interop.c
[vkc]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/gpu/vkc.c
[planar]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/gpu/planar.comp
[nms]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/nms.h
[overlay]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/gpu/overlay.c
[echo]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/echo.py
[traffic]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/next/traffic.py
[raw3]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/raw.tar.xz
[rig]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/rig.csv
[timeline]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/timeline.png
[partial]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/partial.csv
[steps]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/interrupted.csv
[switching]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/switching.csv
[serial]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/serial.csv
[compute]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/compute.csv
[matching]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/matching.csv
[edges]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/edges.csv
[video3]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/video.csv
[audio]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/audio.csv
[radio]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/radio.csv
[disk]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/disk.csv
