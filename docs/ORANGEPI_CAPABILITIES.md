# Orange Pi Zero 3W / Allwinner A733 平台能力与选型依据

[两分钟概览](#两分钟概览) · [硬件分工](#硬件分工) · [工程选型](#工程选型) · [详细技术参考](#详细技术参考) · [术语速查](#术语速查) · [证据索引](#证据索引)

## 两分钟概览

Orange Pi Zero 3W 是一块能运行 Linux 的小型电脑。DuckBuddy 用它读传感器、安排与舵机的通信。它的主芯片 A733 除了八个通用处理器核心，还有专门处理图像、识别物体和压缩视频的硬件。用这些硬件分担视觉处理，机器人就有机会在连续拍摄的同时，按时算出下一步动作。

**连续 31 分钟，四类任务同时运行。** [台架试验](#联合负载基线)使用真实摄像头和传感器。负责计算动作的模型使用模拟输入，结果没有发给舵机。网络传输的是生成的测试数据。

|同时做的事|实测结果|对机器人的意义|
|---|---|---|
|计算下一步动作|每毫秒计算一次，即 1 kHz。**186 万次全部按时完成**，最慢约 0.515 毫秒|在处理图像时仍能按节拍完成这个小模型的计算|
|识别物体并压缩视频|1080p，每秒约 30 帧。**55,980 帧**都做了检测并完成压缩，采集序号连续|同一幅画面能同时用于识别和视频输出|
|从底层控制板 PDB 读取惯性数据|每秒读取 100 次，**186,600 次**均收到有效回复|主机能持续获取新观测。传感器更新和动作计算各有自己的节拍|
|测距、录放音频、联网和读写存储卡|每秒测距约 15 次，双麦录音时同步播放静音。网络数据全部返回，最慢一次约 376 毫秒|可以并行处理多种外设。必须准时完成的计算不宜等待网络|

**为什么要分工？** 图形处理器（GPU）擅长大批相似的数学运算，简单的图像边缘检测却由通用处理器做得更快。神经网络处理器（NPU）能持续识别物体，但另一个小模型可能要排队。不同单元可以共享内存里的同一幅图像，减少重复复制。独立协处理器 E902 也完成了短时定时和通信试验，正式系统仍保留原厂管理固件。

> **这次测试的边界**
>
> **1 kHz 是模拟计算频率。** 完整闭环还要考虑传感器数据有多新、总线交接、控制输出和执行器响应。尚未验证整机能以多高频率安全完成感知、决策和动作。
>
> 长测最高温度约 80.36°C，距实验停测线只有约 1.64°C。机械结构尚未完成最终装配，封壳散热、供电和真实运动负载仍待验证。本次没有超期或丢失回包，其他工况仍可能发生。
>
> **当前工程**　主线包含 500 kbps 舵机直连、PDB 读取与 UART7 双向 DMA。上表中的 100 Hz 为历史定长 IMU 实验，未包含 15 台舵机。联合视觉和推理保留为平台实验。

## 硬件分工

### 平台与外设怎么连接

灰色框是外设，蓝色框是 A733 上的处理单元，绿色框是共享资源。实线表示台架上使用过的接口或数据关系，双向箭头表示可交换数据，虚线表示 E902 **另行短测**的往返通信。不同实验的路径不一定同时运行。共享资源框概括内存访问关系，未逐条画出芯片物理总线。

```mermaid
flowchart TB
  cam["IMX219<br/>摄像头"] --> isp["CSI 接收<br/>ISP 成像"]
  pdb["STM32 PDB · IMU 从机"] <--> bus["HAT · 500 kbps 半双工"] <-->|UART7| cpu["A733 · 8 核 CPU<br/>2 × A76 计算与通信<br/>6 × A55 外设与调度"]
  servo["HD-1910 2S × 15"] <--> bus
  ext["ToF 与音频<br/>Wi-Fi 与 SD 卡"] <--> cpu
  cpu -. "共享 SRAM<br/>消息箱" .-> scp["E902<br/>独立小核"]
  cpu <--> mem["系统互连与共享内存<br/>DMA 搬运数据"]
  isp --> mem
  mem <--> gpu["GPU<br/>并行计算"]
  mem <--> npu["NPU<br/>物体识别"]
  mem <--> media["G2D 缩放<br/>VPU 编解码"]
  classDef external fill:#f3f5f8,stroke:#697b8f,color:#263344
  classDef chip fill:#e4f1ff,stroke:#3874ad,color:#103b60
  classDef shared fill:#e1f6ef,stroke:#31816f,color:#084838
  class cam,pdb,servo,bus,ext external
  class isp,cpu,gpu,npu,media,scp chip
  class mem shared
```

### 模块分别解决什么问题

|硬件|通俗解释与 DuckBuddy 用途|已有依据|
|---|---|---|
|Cortex-A76 大核|通用处理器（CPU）中单核更快的两颗，适合处理有截止时间的计算和通信|实机完成策略计算与只读通信并发|
|Cortex-A55 小核|另外六颗通用核心，可以分担图像任务调度、音频、测距和后台服务|实机可由一颗小核调度整条 1080p 视觉链|
|GPU 图形处理器|能让许多数据同时执行相同运算，也能转换颜色、在视频上叠加测距结果|计算和颜色转换实测，叠加短测，部分接口有问题|
|NPU 神经网络处理器|执行已经转换好的神经网络，例如从画面中找出物体|实机持续推理，多个模型会争用设备|
|CSI 与 ISP|相机接口接收传感器数据，图像信号处理器生成后续能用的画面|实机出图，暗光曝光会改变帧率|
|G2D 二维图形单元|独立缩放、旋转和转换图像，让 CPU 少做逐像素处理|实机把大画面缩成检测模型需要的尺寸|
|VPU 视频处理单元|在硬件中压缩或解压视频，减少通用核心的编解码工作|H.264 长测，其他编码和解码有短测|
|共享内存、系统互连与 DMA|不同单元经互连访问内存。直接内存访问（DMA）可让外设搬运数据，无需 CPU 逐字节复制|实机复用过图像缓冲区，仍有带宽和同步成本|
|E902 协处理器|板上有独立执行程序的小核，原厂固件涉及系统管理，不能当作闲置核心|自编程序只短时上板，新调度器只做离线验证|
|STM32 PDB 与惯性传感器（IMU）|采集和处理惯性数据，按请求返回最新快照|主机分别读取 PDB 和舵机，二者共线|
|摄像头与飞行时间测距（ToF）|摄像头给出外观，ToF 根据光的往返时间测距离|两者可同时工作，尚未标定画面中各点的距离|
|双麦、扬声器、网络和存储|采集声音、播放提示、传输数据、记录日志|录放和传输已验证，回声消除、网络和写卡延迟仍有限制|

## 工程选型

先看任务需要**多快得到一次结果**，再看**每秒要处理多少数据**。有固定截止时间的工作尤其要关注最慢的一小部分请求。

|要做的事|建议从哪里开始|关键对照|
|---|---|---|
|每个周期算一次小策略|单颗 A76，独立于检测任务|[同一 NPU 排队](#排队比单次速度更影响时限)时，即使检测限制到每秒 10 帧，小模型仍有 80/801 次调用超过 10 ms|
|处理成批数据或少量图像|密集重复运算考虑 GPU，短小图像算子先试 CPU 的 NEON 向量指令，缩放先用 G2D|[同尺寸对照](#算子选择看总时间)中，计入传输后 GPU 在乘加上领先，A76 在边缘检测上领先|
|同时识别、编码和测距|让 ISP 处理成像，G2D 缩放，NPU 检测，VPU 编码，CPU 按帧管理结果|[跨帧流水线](#实拍视觉流水线)让前后两帧的工作重叠，一帧花约 40 ms 也能每隔约 33 ms 产出一帧|
|稳定读取传感器|把通信与计算分开，给接收中断留出响应时间|[调频位置](#调度延迟与调频位置)会影响唤醒和接收，固定长度接收不能直接套在[变长协议](#哪些帧适合-dma)上|
|控制持续负载|先复用已验证的工作点，把日志和网络等待放到后台|[共享资源与散热](#内存与热约束)限制持续性能，满频在某些工况下很快触发停测|

### 如何读验证状态

**实现归属**回答去哪里找功能。**验证状态**回答已经证明了什么。两列要一起读，例如，系统镜像提供 NPU 驱动，实验分支实现了检测程序。要在主线使用该程序，仍需单独集成。

- **归属**　主线指 `main` 已有实现，专用实验入口另注明。镜像指原系统提供的驱动、库或工具。实验指仅保存在 `codex/a733-lab` 的实现。未集成表示还没有正式应用实现。
- **状态**　实机表示本板在指定工况通过。部分表示仅短测或验证了部分链路。离线限于构建、模拟或静态核查。未验表示硬件或理论可能支持，但缺少相应实测。问题表示发现失败或明显代价，当前不推荐该路径。

## 能力矩阵

### 计算与系统

|模块与接口|归属|状态|代表性结果与采用条件|
|---|---|---|---|
|A76 / A55，Linux affinity、FIFO、NEON|系统支持，实验布局|实机|CPU7 模拟策略最慢约 515 µs，CPU5 可调度 1080p 视觉。时限敏感任务要隔开调频和中断干扰|
|PowerVR BXM-4-64，OpenCL / Vulkan / GLES|镜像驱动，实验程序|实机|特定 CL FP32 向量循环 56.95 GFLOP/s，仅代表该负载。适合部分算术密集任务|
|GPU 半精度、CL 外部内存|实验|问题|半精度有舍入偏差，CL 导入见过错误数据和崩溃。Vulkan 与 EGL 的不同路径见[逐项核验](#区分句柄可见性和正确结果)|
|VIP9000 系列，VIPLite / NBG|镜像驱动，实验部署|实机|YOLOv5 单跑约 36.4 FPS，联合约 29.95 FPS。适合感知，小网络可能排队数十毫秒|
|DMAengine、DMA-BUF、NSI PMU|镜像与实验|部分|可跨多个引擎复用文件描述符（fd），长测总带宽中位 6.30 GB/s。要同步所有权，不能推定驱动无复制或带宽已饱和|
|E902，CLIC、SRAM、消息箱|独立实验|部分|10 kHz 定时器短测，空载荷核间通信中位 8.83 µs。正式启动保留原厂 SCP|
|E902 新调度器 / 常驻接管|实验 / 未集成|离线 / 未验|队列与调度已模拟，尚无系统管理功能共存保障|
|PREEMPT_RT 实时内核|实验|离线|两套内核与配套模块已构建，未启动，兼容性和收益未知|

### 通信、视觉与外设

|模块与接口|归属|状态|代表性结果与采用条件|
|---|---|---|---|
|UART7，`/dev/pdb-uart7`|主线|实机|24 MHz、除数 3，TX DMA 与 BMODE 循环 RX DMA，按实际进度读取变长应答|
|15 台 HD-1910 2S|主线|实机|历史 50 Hz 全量读取与 IMU 已实测。当前同步库只做过离线验收|
|STM32 PDB|主线|实机|六轴与融合约 997 / 498.5 Hz，历史实测使用 116 B 快照，当前协议为 92 B（仅离线验证）|
|CAM2，MIPI CSI、VIN、ISP、V4L2|镜像与实验|实机|1080p NV12 约 29.95 FPS。长曝光会降帧率，自动成像调节（3A）和几何标定有限|
|G2D，BITBLT、DMA-BUF|实验|实机|合成 720p NV12 缩放并转 640×360 ARGB 约 4.11 ms。优先做缩放、旋转，需校验像素和布局|
|VE / VE2，CedarC、OMX|镜像与实验|实机 / 部分|实拍 H.264 长测，H.265 实拍短测，MJPEG 有合成源验证。编码与推理重叠，检查解码和排空|
|VL53L5CX，I²C2、ST ULD|实验|实机|8×8 约 15 Hz，4×4 约 60 Hz。近距感知保留分区状态和读完时间|
|TLV320AIC3104，ALSA、I²S0 双向 DMA|镜像与实验|实机 / 部分|双通道 48 kHz 录放长测零 xrun，实际回声消除和方位估计未验收|
|AIC8800，Wi-Fi、BlueZ|镜像与实验|实机 / 部分|局域网 UDP 长测收齐，最慢约 376 ms。适合异步遥测，蓝牙仅有发现与共存对照|
|SD，O_DIRECT、fdatasync|镜像与实验|实机|饱和顺读约 23 MiB/s，独立写尖峰超过 500 ms。日志隔离，预热模型与页面|

## 详细技术参考

以下保留测试条件、失败组和计时边界。需要查证时，可从各节的数据链接进入实验提交，或按[证据索引](#证据索引)查原始记录。延迟常用毫秒（ms）和微秒（µs），1 ms = 1,000 µs。窄屏可横向滚动数据表，查看全部列。

|要解决的问题|优先查阅|
|---|---|
|现有程序能调用什么，哪些实现需要另行评估|[适用范围](#适用范围) · [能力矩阵](#能力矩阵)|
|给控制任务留多少时间、算力和热余量|[联合负载基线](#联合负载基线) · [CPU 与实时调度](#cpu-与实时调度)|
|串口为何丢包，能否交给 DMA 或协处理器|[UART7 与 PDB](#uart7-与-pdb) · [E902 与系统管理](#e902-与系统管理)|
|视觉运算放在哪里，哪些缓冲区可以复用|[GPU 计算与共享内存](#gpu-计算与共享内存) · [NPU 部署与排队](#npu-部署与排队) · [实拍视觉流水线](#实拍视觉流水线)|
|哪些资源可能拖慢整机|[外设与共享资源](#外设与共享资源) · [架构选择与未决边界](#架构选择与未决边界) · [证据索引](#证据索引)|

## 适用范围

平台联合负载基准来自 2026-12-20 的测试环境。串口时序及负载结果按各节具体工况解读。当前安装与调用见 [Orange Pi 硬件访问](ORANGEPI.md)。

**硬件与系统**

- Zero 3W、A733、HAT、STM32G031F8P6 PDB、LSM6DSV16X、IMX219、VL53L5CX、双麦和扬声器。
- 作者镜像 Orange Pi 1.0.2 Trixie，Debian 13.6，AArch64，`6.6.98-sun60iw2` SMP PREEMPT，HZ=250、NO_HZ_IDLE、`arch_sys_counter`。约 3.8 GiB 可见内存，系统 SD 为 `mmcblk1`，枚举约 29.3 GiB。
- 根 compatible 沿用 `orangepi-4-pro`，识别板型需同时看发行信息、DTB 与外设。已启用项目 UART7 覆盖层和专用驱动。[镜像清单][inventory] · [设备与电源域][resources]

**执行条件**

系统可见 GICv3、wakeupgen、DMAengine、IOMMU 和 DMA heap。实验临时更换模块、亲和性、频率与 PM QoS，保留原厂热保护。该平台联合实验中运动服务已隔离，PDB 仅用空载荷 INFO、IMU，未通过这些请求检查舵机在线数。

相机接回后的“合装”指外设接通。机械结构、外壳风道、最终散热、供电和运动负载仍未按成品验证。没有直接的整板功率或能效测量。[接线核对][live] · [联合负载配置][runner]

**数字口径**

- 周期延迟从单调时钟的计划释放点起算，完成时间包含唤醒延迟。
- 视觉延迟从 V4L2 驱动时间戳起算，取两条处理路径较晚的完成点。
- CPU 进程占用以一核为 100%，整机忙碌率用全核统计。
- P99.9 表示 99.9 分位，即约 99.9% 的观测值不超过该数。最大值仅为观测最大。结果没有跨板、跨镜像或跨环境温度的保证。

## 联合负载基线

**31 分钟内，策略计算全部按时，视觉处理和只读通信持续运行。** 网络偶发的长延迟和有限的散热余量仍是部署约束。下面的分工是一组已测配置，后续可按负载重新分配。

### 一个有明确条件的参考布局

**线程在哪个核运行，硬件中断由哪个核响应？** 蓝色框按调频域划分任务，同组核心共用频率，图中标注长测设置的频率上限。绿色框标出实际响应中断的核心。通信线程在 CPU6，串口中断和 DMA 完成通知可以由其他核处理。

```mermaid
flowchart TB
  subgraph fast["A76 共用频率 · 1196 MHz"]
    C6["CPU6 · 通信<br/>100 Hz 只读"]
    C7["CPU7 · 策略<br/>1 kHz 模拟"]
  end
  subgraph light["A55 共用频率 · 1014 MHz"]
    L1["CPU5 · 视觉调度<br/>CPU4 · 音频录放"]
    L2["CPU3 · 测距、网络、SD<br/>CPU0–2 · 系统与后台"]
  end
  subgraph irq["硬件中断 · 响应核"]
    I4["CPU4 · UART7<br/>CPU0 · DMA 完成"]
    I1["CPU1 · SD、采集、ISP<br/>CPU2 · I²C、G2D、GPU<br/>NPU 和视频编码"]
  end
  C6 ~~~ L1
  C7 ~~~ L2
  L1 ~~~ I4
  L2 ~~~ I1
  classDef work fill:#e4f1ff,stroke:#3874ad,color:#103b60
  classDef interrupt fill:#e1f6ef,stroke:#31816f,color:#084838
  class C6,C7,L1,L2 work
  class I4,I1 interrupt
```

#### 布局与调度参数

[长测报告][deep]的 `steady` 组选用普通 PREEMPT，两个簇使用 performance，上限分别为 A55 1014 MHz、A76 1196 MHz。应用按核绑定，未通过启动参数独占 CPU，仍有内核工作可进入实时核。非绑定 workqueue 掩码为 `3f`，持有 `cpu_dma_latency=0` 请求。下表给出当时的**有效**位置，IRQ 编号及默认路由可能随启动改变。

|逻辑核|用户任务|中断与约束|
|---|---|---|
|7 / A76|预热、锁页、单线程 ONNX Runtime（ORT），FIFO 60，绝对时间唤醒|避免在此核执行变频操作|
|6 / A76|FIFO 50，100 Hz 单笔在途只读 PDB|与 CPU7 共享调频域|
|5 / A55|相机、预处理、异步推理及编码调度|不占用通信线程所在核|
|4 / A55|双麦录音、数字静音播放|UART7 IRQ 在此核，循环 DMA 完成另走控制器|
|3 / A55|ToF、UDP、SD 文件读写|网络发送的是生成载荷|
|0–2 / A55|系统与后台工作|DMA 控制器在 0，mmc1、VIN、ISP 在 1，TWI、G2D、GPU、NPU、VE2 在 2|

### 31 分钟复测

策略执行 1,860 秒，外设先启动、后退出，含收尾约 1,901 秒。8 个进程均返回 0，无提前退出。各设备按各自的计数和时间窗口统计，不能直接把全部帧数除以 1,860 秒来计算帧率。

[总表 `steady`][rig] · [策略循环][ort] · [统计实现][report] · [原始包][raw3] 中的 `steady/done.json`、`affinity.txt`、`dma.txt` 和各进程逐条记录可交叉核对。

**每拍的 1,000 µs 用了多少？** 两列时间都从 CPU7 计划释放任务的时刻起算，完成延迟已经包含唤醒时间。横条显示完成延迟，每格约 50 µs，20 格相当于一整拍。

|统计量|到线程唤醒 µs|到策略输出核对完成 µs|完成延迟对照|
|---|---:|---:|---|
|平均|5.205|116.425|`██▍`|
|P50|5.316|110.954|`██▎`|
|P95|6.255|151.851|`███`|
|P99|7.185|192.920|`███▉`|
|P99.9|13.811|300.878|`██████`|
|最大|124.258|514.682|`██████████▎`|
|本次时限|—|1,000|`████████████████████`|

**1,860,000 拍中，0 拍超期（完成延迟 ≥1,000 µs）。** 测量段无缺页，最大输出差约 4.77×10⁻⁷。输入为 64 组循环使用的仿真观测，动作输出只与参考比较。单次只读 IMU 往返时间的中位数就达 1.600 ms，无法在这条 1 ms 计算路径里逐拍同步等待读取。

|同时运行的任务|完整观测窗口的结果|
|---|---|
|实拍、缩放、推理与编码|55,980 帧，29.9546 FPS，序号缺口与 V4L2 错误标志均 0。G2D、VIP、VE2 各 55,980 次 IRQ，PVR 111,984 次。每帧有编码数据和非零推理周期，H.264 平均 3.994 Mbps|
|视觉两路完成|平均 40.20 ms，P50 40.16，P95 40.37，P99 41.63，P99.9 44.36，最大 47.02 ms。GPU 转换、NPU 硬件、后处理、编码分别平均 1.31、28.18、1.37、9.90 ms，存在重叠。共 134,385 个候选，NMS 保留 23,078 个|
|UART7|INFO 1 次、IMU 186,600 次。IMU 往返 P99 / P99.9 / 最大 1.663 / 1.702 / 3.702 ms。硬件 OE、软件丢弃、帧错、奇偶错、BREAK、CRC、超时均 0。调用进程占一核 0.262%|
|ToF 与音频|8×8 共 28,608 帧，15.070 Hz，序号无缺口。双声道 48 kHz S16_LE 采集到空设备并静音播放，日志中 0 次 xrun|
|Wi-Fi 与 SD|UDP 186,700 个不同序号均返回，0 乱序，619 个超过 25 ms。18,670 次 64 KiB 直接读，623 次 64 KiB 写入并同步|
|CPU、内存与温度|视觉进程占一核 23.47%，全机按 `/proc/stat` 排除 idle 与 iowait 后忙碌率 4.51%。NSI 总计中位 / P99 为 6.297 / 6.724 GB/s。五温区约每 0.5 秒采样，最高 80.358°C|

保留一个重要例外。运行中发生 **1 次 Wi-Fi SDIO 重调谐报错**，随后恢复，见[网络与存储](#网络与存储)。ISP 启动仍有告警。这里的零超期、零缺帧分别描述对应计数，不能解释成驱动无异常。见[原始时序图][timeline]。

#### 长测中的变化

![31 分钟联合负载，分别展示最高温区与两簇频率、每秒策略完成时间、单帧视觉延迟和只读 IMU 往返时间][trend-img]

**读图**　横轴均为分钟。左上红线是最高温区（°C），蓝绿线按右轴读频率（MHz），虚线为 82°C 停测线。右上橙、蓝线是每秒最慢值和 P99（µs），虚线为 1,000 µs 时限。下排分别是单帧处理和串口往返（ms）。各窗口起止不同，温度曲线末段包含任务退出后的降温。

**计算和散热的余量不同。** 策略最慢一次只用了约一半的周期，温度却已接近停测线。成品能否长期维持这一负载，还取决于机身内部的散热条件。

### 可比的对照与失败记录

- [CAM2 前期并发][live-rig]的 `full` 组用 120 秒浮点递推，完成 P99.9 为 14.07 µs。`policy` 组换成真实策略模型的模拟输入及 SD 直读，60,000 拍无超期，P99.9 / 最大为 367.40 / 498.45 µs。该阶段用 NEON，输出止于张量摘要。首次与 SD 同时冷启动超过附加 5 秒等待，`timeout/policy.rt` 为空。预热后通过，具体阻塞点未捕获。[原始记录][raw2]
- [首轮长测 `soak`][partial] 以 1794/2002 MHz 起步，按温度三次降低上限。独立监督记录 81.479°C，主采样峰值 80.653°C。最后 1,093.7 秒在 1014/1196 MHz 仍有 29.955 FPS，成为复测选点依据。[分段数据][steps]
- `soak` 的 ToF 实际 15.0667 Hz，先采完 28,050 帧。监督程序在 1,860.268 秒将其正常退出误判为异常，打断策略文件写出。相机、UART、ToF 的完整行重叠 1,860.798 秒，但策略只有 860,103 拍可读，**整轮失败**。复测增加 ToF 余量并记录提前结束，保留完整任务和停测约束。原包中的 `soak/failed.txt` 与截断文件独立保留，未拼接样本。

## CPU 与实时调度

**任务在哪个核上等待、哪个核负责调频，会改变最慢几次的耗时。** 选择 A76 跑周期计算时，还需要确认同一颗核是否也在处理变频和设备通知。把其他工作移到 A55 能减少争用，但内存带宽仍然共享。

### 单核、缓存与共享负载

|CPU|默认 governor 与范围|L1 数据 + 指令 / L2|64 MiB memcpy|FP32 NEON 循环|
|---|---|---|---:|---:|
|0–5，Cortex-A55|ondemand，416–1794 MHz|32 + 32 / 128 KiB|2.92–3.21 GB/s|约 2.34 GFLOP/s|
|6–7，Cortex-A76|schedutil，416–2002 MHz|64 + 64 / 256 KiB|5.83–5.84 GB/s|约 8.8 GFLOP/s|

[逐核寄存器探针][cache]在八核均读到 1 MiB 统一 L3、64 B 行，HWCAP 有 ASIMD、FP16、点积及原子指令。sysfs 的共享掩码不能确定物理拓扑。表中吞吐只对应[该微基准][cpu-bench]。

CPU6 的 32 KiB、512 KiB、8 MiB 随机依赖访问约 2.12、18.77、147.98 ns。多设备 `sustain` 并发时，8 MiB 访问增至约 260 ns，拷贝降至 3.73 GB/s。绑核不能隔离末级缓存和内存流量。[基础报告][base] · [原始包][raw1]中的 `cache.txt`、`cores.log`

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

**读表**　横条每格约 25 拍，显示完成耗时至少 500 µs 的次数。其中只有达到 1,000 µs 的部分才算超期。

|发起变频的核|SD 直读|完成 ≥500 µs|完成 ≥1 ms|完成 P99.9 / 最慢 µs|
|---|---|---:|---:|---:|
|CPU6|无|0|0|31.37 / 92.91|
|CPU6|有|0|0|28.14 / 55.29|
|CPU7|无|`████████████████` 399|12|995.04 / 1027.77|
|CPU7|有|`███████████████▍` 386|9|985.81 / 1019.90|

CPU7 发起的 785 拍长尾全部落在本核变频窗口，21 次超期中 17 次降频、4 次升频。移到同频域 CPU6 后，两组仍分别有 2,417、2,373 拍在过渡期间到期，但均小于 500 µs。**发起核的位置本身足以影响确定性。** 默认 schedutil 读盘复测也观察到窗口外的 715.98 µs 长尾。早期 306 次超期没有同步追踪，无法逐次归因。

控制线程应预热、锁页、使用绝对时限，分开设置用户线程与 IRQ 亲和性，并核对调频工作实际执行位置。

### PREEMPT_RT 的边界

**目前没有可对比的 RT 实机延迟数据。** 原板未开 FTRACE 或 KPROBES。实验基于[指定公开 BSP 与构建脚本][rt-build]，在 6.6.98 上采用可应用的 6.6.99-rt58 补丁。公开源码与镜像构建时间不同，不能保证逐字一致。

[原始构建清单][kernel]的 322 个模块后续补齐两个 TLV320AIC3x 模块，形成低开销 `6.6.98-rt58-duck-lab+` 和观测版 `6.6.98-rt58-duck-trace`，各 324 个同版本模块。离线核对 24 个已加载模块的依赖、四项 DT 覆盖层、U-Boot 头和 471 条 initramfs 归档。观测版另有 NO_HZ_FULL、RCU_NOCB_CPU、IRQSOFF、函数追踪及 [DMA 释放补丁][dma-fix]。

两套均**未在板上启动**。独立试启动脚本只在开发机构建。现板缺少已验证的早期失败自动回退及带外恢复链。不能假设 RT 会缩短延迟，或直接沿用普通内核的模块、锁语义、DMA 回调和中断线程优先级。详见[平台分析][platform]、[恢复条件][repro3]及[原始包][raw3]内 `rt-release.txt`、`rt-trace.txt`。

## UART7 与 PDB

**传感器多久产生一组数据？主机多久取一次？一次交换又要多长时间？** 这三项决定控制程序拿到的观测有多新。固定长度的惯性数据可以交给 DMA 接收，包含舵机反馈的变长回复还要逐帧识别边界。

### 三种时间尺度

|来源|含义|可用的设计依据|
|---|---|---|
|[PDB 采集](PDB.md)|六轴约 997 Hz、融合约 498.5 Hz|每路有独立的采样计数、序号和发布时间|
|[主机同步周期](../code/orangepi/io/robot.cpp)|每 20 ms 直接读取 15 台全量反馈与 IMU|旧快照整组采集约 11.2 ms，需单独评估数据年龄和超期|
|实验 ORT|CPU7 每 1 ms 处理模拟输入|可评估本地计算预算，未覆盖真实观测到执行器的闭环|

默认配置使用 500000 bps、8N1。含 HAT 前导的 15 台全量同步读占 339 B，IMU 请求与应答合计 115 B，两次读取的理论线速下限合计 9.08 ms。换向、设备应答间隙和主机调度另计。15 台每台只读位置速度时线速下限降至 5.78 ms，加入慢字段和并发负载后仍可能超过 10 ms。上述均为只读预算。旧快照的 50 Hz 直连基线曾连续运行 90,259 拍，未验证带载写控制。

### 线速、接收与失效机制

[UART7 驱动](../code/orangepi/driver/pdb_uart.c) 独占 7080000.uart。单个 TX DMA 描述符最多 288 B，完成回调归还缓冲区。RX 用 16 KiB BMODE 环，按 residue 读取变长回复。主机验证每台的 ID、长度、设备错误字和校验和，PDB 回复独立检查序号和 CRC。详见[协议](PROTOCOL.md)。

#### 时钟与波特率

R-APBS1 和 R-TWI、PMIC 共用时钟。正式配置保持 24 MHz，UART 16 倍采样除以 3 得 500000 bps。历史 1 Mbps 方案用 200 MHz / 12 再除以 16，实际约 1.041667 Mbps，偏差 +4.17%。下列 FIFO 失效和定长 IMU 对照来自这一历史配置，不能直接套用其往返时间。

#### 可复现证据

当前驱动区分硬件 OE、软件丢弃、线路错误和 DMA 错误。[历史实验模块][rx-driver]的时间窗展示了 FIFO 对 IRQ 延迟的敏感性。

动态调频、CPU6 同核收发、1/4 FIFO 的 `fifo16` 在第 4 笔仅收 120 B，OE +1、软件丢弃 0。

从 TX 发起后 17.417 µs 开始 2002→780 MHz 切换，40 µs 探针间隙达 1027.712 µs，约 1034.67 µs 发现 OE。1/2 FIFO 同样失败。64 B 硬件 FIFO 在 1 Mbps 8N1 下约容纳 640 µs，积到 16 B 后只剩约 480 µs。增大软件队列无助于这个窗口。[串口逐组统计][serial]

#### 因果边界

保持 CPU6 调用，把 RX IRQ 移到 CPU4 或 CPU7，探针仍见约 1.05 ms 间隙，但分别完成 1,000、800 次 IMU 读取。仅限制深睡或仅固定小核仍会丢包。[旧驱动对照][uart-old]和上述变频实验支持本核服务延迟导致硬件 FIFO 溢出的解释。BSP CPU PLL 更新中的关中断锁和锁存轮询是源码线索。

约 3 ms 通知窗口还含调压等工作，未逐指令定位关中断时长。

[早期只读记录][imu]中，单独提高读线程优先级并绑 CPU7，在 500 Hz 下只收到 73 个完整 IMU 回复，序号 75 停止。改成 IRQ 在 CPU6、读线程在 CPU7、performance 并关闭 BUSY 探测，500 Hz 连续 2,000 笔通过，P99 为 1.688 ms，不设发送间隔约 608 Hz。

多项条件同时变化，不能只归功于绑核。另一次实拍并发的 `little` 组在第 3 个 PDB 序号缺少完整回复，视频收齐也未计作联合通过。[实拍失败记录][live]

### 哪些帧适合 DMA

![不同 UART 接收方式和并发条件的只读 IMU 包往返时间，中位数、P99 和最慢值][serial-img]

**读图**　[图中各组][serial-fig]的横轴为往返时间（ms），圆点、菱形与竖线依次表示中位、P99 和最慢值。只统计成功的 IMU 包，各组请求频率、任务负载与样本数不同。末行来自长测，不能只按最慢一次给接收方式排名。超时和接收错误见[完整统计][serial]。

[只读探针][serial-impl]每组先发 1 次 INFO，下表次数和往返统计只计随后成功的 IMU。前四组均为独立短测。

|实验接收方式|条件|IMU 次数|P99 / 最慢 ms|
|---|---|---:|---:|
|单次定长 DMA|动态，100 Hz|2,000|1.825 / 2.624|
|BMODE 循环 DMA|动态，100 Hz|2,000|1.759 / 2.381|
|单次定长 DMA|performance，500 Hz|3,000|1.652 / 1.704|
|BMODE 循环 DMA|performance，500 Hz|3,000|1.648 / 1.669|
|BMODE 循环 DMA|`steady` 联合负载，100 Hz|186,600|1.663 / 3.702|

早期轮询 DMA residue 在 INFO 超时。普通循环 DMA 约 947 µs 就通知，开头读到重复的 `D5 D5 52 52`。对照 BSP 启用 BMODE 后得到 `D5 52 06 01`，先收 33 B INFO，再用 16 槽、每槽 134 B 的环逐包接收。完成通知走 DMA 控制器 IRQ。

原 BSP 释放通道后仍保留扩展描述符指针，实验驱动按提供者生命周期分配，反复加载有小额驻留成本。仅 RT 观测版包含清理补丁。

定长槽收到短包后继续填充，可能拼接下一帧。当前实现以 DMA 字节进度和协议边界分别判断接收和事务完成。单一长度的长测不能证明所有变长业务均可靠。

## E902 与系统管理

**正式运行时保留原厂系统管理固件（SCP）。** E902 已展示出精确定时和快速核间通信的潜力，但短时接管没有验证整机休眠、唤醒和供电管理能否长期正常。

E902 为 RV32EMC，约 200 MHz，MTIME 约 26 MHz。已验证的 SRAM 试验区共 32 KiB，24 KiB 给代码与栈、8 KiB 共享。Linux 通过受控映射、发布序号和屏障交接数据，消息箱只负责通知。裸机通过 CLIC、绝对定时和 WFI 工作。该镜像没有可直接用的厂商 remoteproc / RPMsg 端点。

- **短时实机**　独立[定时与 IPC 固件][ipc-fw]不操作 UART 或 DMA。约 328 ms 内记录 3,277 次 10 kHz 中断，ISR 读取 MTIME 时最晚 13 tick，约 0.50 µs。5 种载荷各 1,000 次校验往返，空载荷中位 / P99 为 8.83 / 11.30 µs，单向 256 B 时为 26.42 / 35.07 µs，3,072 B 的双向有效吞吐约 30.04 MB/s。[IPC 表][ipc] · [计时端][ipc-host]。不能外推长时抖动或引脚时序。
- **离线**　[新调度器][scp]使用双向各 32 槽 SPSC、64 B 记录和绝对时限跳拍。宿主双线程验证 100 万次往返，QEMU 用户态覆盖 10 万次调度计算及回绕、背压、错误注入。未在 E902 上运行新版本。[模拟记录][raw3]见 `scp.txt`。
- **正式选择**　保留 SCP。SRAM 字符串与 BSP 固件调用提示唤醒、复位、PMIC、DDR 待机与 DFS 等依赖，未证明每次调用的实际归属。恢复 SCP 后可重启不代表撤下 SCP 时保护仍完整。尚缺可审计的共存入口、时钟与中断归属、跨核一致性和失效恢复保障。RTOS、外设接管及长期独立控制均未验，Linux 还在使用音频、I²C 等 DMA 通道。

## GPU 计算与共享内存

**选 GPU 时，要把上传、计算、等待和读回都算进去。** 同样大小的输入，处理大量重复乘加时 GPU 占优，算局部边缘或滤波时单颗 A76 更快。如果上游与下游都能直接访问同一块内存，结论还可能随传输成本改变。

PowerVR BXM-4-64 MC1，驱动 24.2@6603887。枚举出 OpenCL 3.0、Vulkan 1.3.277、OpenGL ES 3.2，GPU devfreq 列出 400–1008 MHz。短命令不能靠低频 sysfs 采样推断瞬时频率。

首轮曾做无头 GLES 渲染、Vulkan 缓冲填充和 CL 计算，后续已经用[同源算子][kernels]和[主机执行器][bench]实际运行三种计算后端。版本与格式枚举见[原始包][raw3]的 `cl.txt`、`egl.txt`、`vk.txt`、`extensions.txt`。

### 算子选择看总时间

[计算矩阵][compute]中 512×512、单次提交、GPU 工作组 128 的耗时中位数，单位 ms。CPU 为单核 NEON 原生内存，GPU 列为**提交至等待完成 / 含上传和读回的总耗时**，不含编译。总时间按每次相加后取中位。每组预热后采 5 次，首个正式输出做全元素核验。64²、256² 各采 8 次，短组不适合推断罕见长尾。

![512×512 单次运算，A55、A76 和三种 GPU 计算接口在四个任务上的耗时中位数][compute-img]

**读图**　每个小图独立设刻度，横轴为毫秒，越短越快。深色是提交到完成，浅色延伸至含上传、读回的总耗时。CPU 直接使用原生内存。左上与右上是大量重复的乘加，下面两个算子分别找图像边缘和在平滑图像时保留边界。

以左上的 OpenCL 为例，上传中位约 0.37 ms，提交到完成约 2.36 ms，读回约 1.49 ms，全程中位 4.21 ms，仍快于 A76 的 16.21 ms。换成 Sobel 边缘检测，只算 GPU 提交到完成也要 3.51 ms，A76 全程仅 0.53 ms。[原图][compute-fig]及下表保留同一工作量的对照。

|相同输入和操作|A55|A76|OpenCL|Vulkan Compute|GLES Compute|
|---|---:|---:|---:|---:|---:|
|FP32，float4，每元素 256 次 FMA|58.80|16.21|2.36 / 4.21|6.06 / 7.47|3.39 / 4.82|
|UINT32，128 步乘加|42.79|30.82|1.41 / 3.57|2.42 / 3.97|4.56 / 5.99|
|Sobel 3×3 梯度|1.77|0.53|3.51 / 5.63|2.15 / 3.53|4.72 / 6.13|
|9×9 保边均值|25.40|7.15|49.75 / 53.85|24.95 / 26.84|18.18 / 19.75|

- **算术密度**　上述 CL FP32 在数据驻留时按每次 FMA 两个运算折算 56.95 GFLOP/s，换成标量约 11.14 ms。Vulkan 改 32 线程后约 4.16 ms。[早期 CL 测试][compute-old]为 24.13 GFLOP/s，读回 2 MiB 约 15.58 ms。输入、向量化、批量和传输方式不同，均不代表硬件峰值。UINT32 的 CPU 实现有单条依赖链。
- **访问模式**　Sobel 按行、按列重排、共享 18×18 tile 在 Vulkan 分别为 2.15、3.26、2.38 ms。分块把 GLES 从 4.72 降到 2.39 ms，CL 却从 3.51 增至 6.39 ms，不能跨后端照搬。局部存储枚举为 4 KiB，未测实际寄存器压力。

#### 在两组图像特征间寻找对应点

以下是[合成描述子匹配][matching]中的 1024×1024 组，每个特征为 128 维，均由 CPU6 运行或提交。横条按每格约 4 ms 绘制，数值为 10 轮中位数，越短越快。GPU 总耗时含上传和索引读回，优化版还含输入重排。完整矩阵只用于核验，另行读回。

|实现|总耗时 ms|总耗时对照|其中 GPU 提交至完成 ms|
|---|---:|---|---:|
|A76 NEON，基础组|11.34|`██▉`|—|
|OpenCL，基础组|71.07|`█████████████████▊`|70.09|
|A76 NEON，优化对照组|11.24|`██▊`|—|
|OpenCL，转置与局部归约|64.37|`████████████████▏`|62.22|

四种规模（128、256、512、1024 个特征）每轮都另行核对完整矩阵和索引。转置输入与局部归约让 1024×1024 组的 GPU 总耗时减少约 6.70 ms，但相同输入的单核 A55 约 61.14 ms，A76 约 11.24 ms。**四档都适合保留 NEON。** 这组数据不能外推实拍跟踪精度。

#### 两个进程共享 GPU

两个进程同时跑 CL 和 Vulkan，512²、float4、128 线程、每批四遍时，CL 每遍等待的中位数从 2.82 增至 5.65 ms，Vulkan 约 5.96 ms。未保证每组精确重叠，不能叠加两套 API 的峰值。GPU 与 NPU 也共享内存带宽，见[总线对照](#内存与热约束)。

### FP16 必须核对舍入

Vulkan 的双路 FP16 在本递推中通过数值检查，512² 单次等待约 21.50 ms，A76 约 16.21 ms。GLES 只验证 FP32 和整数，不能把 mediump 计作已证实的 FP16。

CL 报告 `HALF_FP_CONFIG=0x26`，包含最近舍入与 FMA。原生 half2 的 256 步递推对逐步最近偶数参考最大差 **0.137695**，关闭优化后仍失败。三个规模、两种批量都与逐步向零参考相符，此结论仅限该表达式。

显式 `convert_half2_rte` 仍差 0.027344。

用 FP32 FMA 加整数尾数舍入可在本组正值且无次正规数的范围内做到零差，但单次等待约 42.59 ms，不能计作原生 FP16 吞吐。查[数值复核][recheck]和[计算表][compute]的 `bench-cl6`、`repeat`、`noopt`、`rtz`、`rte`、`bits`，保留失败组的精度和耗时。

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

**持续识别画面适合用 NPU，必须按时返回的小策略优先考虑 A76。** 大模型运行期间，小模型即使只需很短的计算时间，也可能等上几十毫秒。下面把模型单跑时的速度、数值误差和共享设备时的等待分开比较。

### 模型、数据类型和测量边界

这块板上的 NPU 为单设备单核，运行在 852 MHz，另列 492 MHz 档。vipcore 日志为 2.0.3.5，用户库为 2.0.3.2，使用 libNBGlinker、libVIPhal 和 VIPLite。

已验证的[转换链][convert]为 ONNX → ACUITY 6.30.22 / Pegasus 导入 → 浮点导出或用样本量化 → Vivante IDE 5.11.0，目标 `VIP9000NANODI_PLUS_PID0X1000003B` → NBG `.nb`。

板端[执行器][vip]配置输入输出、缓存维护、提交与等待，用硬件周期、IRQ 和结果同时核验。

已覆盖含卷积、池化、Gemm、ELU 等图组合，可能发生算子融合，不能把整图成功当作逐算子覆盖。未实测理论 TOPS 对应的峰值，选型依据为相同图的误差、总时间和排队分布。

[单模型数据][nets]中 `alpha_stand` 为 61 入、14 出，performance 下每组 1,024 次，64 组独立均匀模拟输入循环复用。CPU 计 ONNX Runtime（ORT）的 Run 调用，VIP 计同步调用，输入打包、输出失效和比较另列。误差相对 x86 ORT，不能用于评估动作质量或 14 输出到 15 个关节的映射。

#### 同一站立策略的调用时间和误差

横条每格约 16 µs，越短表示平均调用耗时越少。**同一模型，不同数值表示**，应把条形和右侧误差一起读。CPU 使用 FP32，标有 VIP 的行是 NPU，列出各自的转换目标。仅比较调用，不含完整应用的输入准备和输出处理。

|后端|平均耗时对照|调用均值 / P99 µs|平均绝对误差|进程 CPU，单核为 100%|
|---|---|---:|---:|---:|
|A55 单线程|`█████████████▉`|221.48 / 451.85|<0.000001|约 100%|
|A76 单线程|`████▉`|78.70 / 124.11|<0.000001|约 100%|
|两颗 A76|`███▊`|60.94 / 85.30|<0.000001|约 199%|
|VIP FP16|`███████████████▌`|247.87 / 273.92|0.001060|3.8%|
|VIP INT16|`██████▍`|102.32 / 131.06|0.000838|9.0%|
|VIP UINT8|`█████▏`|81.29 / 110.28|0.116895|10.9%|

**看速度，也看误差。** VIP UINT8 调用均值与 A76 单线程相近，平均绝对误差却达到 0.116895。VIP INT16 调用稍慢，但在这组输入上误差降至 0.000838。两颗 A76 的平均调用更快，代价是接近占满两核。

首轮只取 1 条校准样本时，INT16 和 UINT8 误差分别约 1.079、1.307。上表采用 48 条。INT16 是量化目标，站立模型输入仍为 FP16，输出为定点 INT16。验证的是**无符号 UINT8** 非对称量化，不能推广到有符号 INT8 或任意模型。

- 小型随机权重 MLP / CNN 在 A76 单线程均值 6.22 / 39.43 µs，相应 VIP INT16 MLP / UINT8 CNN 为 49.20 / 52.54 µs。公开分类样例中 LeNet、ResNet50 硬件时间约 81 µs、8.154 ms。YOLOv5 固定 640² 输入约 27.4 ms、36.4 FPS，不含采集、预处理和 NMS。[基础报告][base]
- [梯度网络][edges]将 1/255 缩放折入首层，160² 输入、158² 输出，各 128 次。UINT8、INT16、FP16 设备平均时间从 47.0、98.9、6383.9 µs 降至 45.0、82.5、4740.7 µs。UINT8 输出失效、转换和逐点校验却平均花 1.22 ms。整套验证吞吐约 691 FPS，而 CPU6 FP32 约 2565 FPS。

下游如果只要少量特征，应尽量减少大张量读回。

### 排队比单次速度更影响时限

[同一 NPU 上的竞争试验][queue]把 INT16 站立网络目标设为 100 Hz，持续 8 秒，另一个进程提交 YOLOv5。数据见 [`queue-*-stand` 记录][nets]。这里比较单次调用，未计上游采样和下游总线等待。异步 trigger 后立即 wait 也不能证明多张图真正并行。

**100 Hz 小模型在 8 秒内的慢调用占比**　每格代表已完成调用的约 5%。横条越长，超过 10 ms 的比例越高。不限速时总次数也减少，图中未把没有发出的请求补成成功或失败。

|共享 NPU 的 YOLOv5 负载|超过 10 ms / 已完成|占比|慢调用占比对照|
|---|---:|---:|---|
|不运行检测|0/801|0%|—|
|限制为 10 FPS|80/801|10.0%|`██`|
|限制为 30 FPS|241/800|30.1%|`██████`|
|不限速|291/291|100%|`████████████████████`|

另一组 YOLO 与 UINT8 梯度网络共 472 次 VIP IRQ，对应 254 和 218 次调用。小图设备平均约 115 µs，但调用中位从独跑 71.8 µs 升至 24.76 ms，目标 50 Hz 仅得到 36.24 Hz。感知可以用有界队列、按帧调度。小策略优先留一颗 A76，避免把其时限绑定到视觉网络的排队状态。

## 实拍视觉流水线

**一帧画面可以同时用来识别物体和压缩视频。** 关键是把不同工作分给专用硬件，还要等上一位使用者读完，再覆盖它正在使用的图像数据。

### 帧的去向与所有权

同一帧从相机取出后分两路。一条把图缩小并找出物体，另一条保留原分辨率压缩视频。**实线**是 `steady` 长测路径，**虚线**是另外验证过的短测替代路径。箭头表示数据依赖，绿色框标出复用的相机缓冲区和网络输入张量。fd 是程序交给设备的缓冲区标识。

```mermaid
flowchart TB
  A["CAM2 · IMX219"] --> B["MIPI CSI · TDM<br/>ISP0 · scaler.8"]
  B --> C["VIN · video8<br/>1080p NV12<br/>5 个 DMA-BUF"]
  C --> D["G2D 缩放<br/>640×360 NV12"]
  D --> E["GPU · Vulkan<br/>颜色转换"]
  D -.-> F["CPU · NEON<br/>颜色转换"]
  E --> G["共享 RGB 张量<br/>640×640<br/>VIPLite 导入 fd"]
  F -.-> G
  G --> H["NPU · YOLOv5<br/>异步推理"]
  H --> I["CPU 解码结果<br/>NMS 去重"]
  C -->|"相机 fd"| J["VPU · VE2<br/>H.264"]
  C -.-> K["GPU · Vulkan<br/>合成 NV12"]
  L["ToF<br/>8×8 诊断格"] -.-> K
  K -.->|"合成图 fd"| M["VPU · VE2<br/>H.264 / H.265"]
  classDef shared fill:#e1f6ef,stroke:#31816f,color:#084838
  classDef task fill:#e4f1ff,stroke:#3874ad,color:#103b60
  class C,G shared
  class D,E,H,I,J task
```

**为什么单帧约 40 ms，仍能每秒处理约 30 帧？** 每隔约 33.4 ms 就有新帧到达。前一帧还在推理时，G2D 已可缩小下一帧，编码也能与推理同时进行。因此，等一帧从头到尾做完的时间（延迟）可以长于相邻结果的平均间隔。若每一帧都等两路全部完成后再开始下一帧，实测就会丢帧。

叠加路径把深度矩阵画成诊断格。它验证了共享图像上的合成与编码。ToF 与视频只共用主机时间轴，尚无几何配准。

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

#### 相机与 ISP

早期两路无法读取传感器 ID，延长初始化也失败。重新接好 CAM2 后 `imx219_2` 沿 MIPI、CSI、TDM、ISP0 到 `/dev/video8`，空置 CAM1 的错误不能替代 CAM2 判断。

MCLK2 为 24 MHz，CSI 与 ISP 为 324 MHz。实采 1080p、720p NV12 和 VGA NV21。申请 3280×2464 返回 1080p，请求 60 FPS 仍约 30。

暗光只设置 S_PARM 时曝光约 90–100 ms，实测 11.11 FPS。配合 AWIspApi `ispSetFpsRanage(30)` 后约 30 ms，增益上升、噪声代价随光照而变。OTP、TDM、翻转和底层帧率接口有告警，启动时有 AEWB 统计跳过，不能承诺任意场景锁帧。[实拍记录][live]

#### 布局与绿边

该单缓冲 NV12 分配 3,133,440 B，有效图像 3,110,400 B，UV 从 Y 后 1920×1080 B 开始。按 1088 对齐高度计算会偏后 15,360 B，导致色度整体移位和底部 16 行发绿。只裁底边不能纠正前者。

[作者采集程序补丁][green]记录了当时的修正，未移入主线。长测最初 4 帧仍有色度尾部零值，最高 15.71%，第 5 帧起未再出现。换格式或驱动要重新确认平面布局。

#### G2D 与编码

G2D 未设 `bbuff` 时 ioctl 成功却全黑，修正后另有旋转约 1.17 ms、28×28 亮度直送 VIP 的合成对照。

[首轮记录][base]中 OMX 非限速合成源 H.264 的 720p / 1080p / 2160p 墙钟约 110 / 53 / 13 FPS，1080p HEVC 约 53 FPS。EOS 曾少 1–2 帧，720p 在 EOS 前留 150 ms 后三种编码各收齐 120 帧。应按输出计数排空，不能把此等待值当成通用规则。[编码与解码表][video1]

#### 码流有效性

实拍 AVC 初版 Main 参数有硬件中断但解码报错，改用 High、Level 5.1、`nFrameNumInGroup=1` 等组合后验证通过。

长测核对逐帧字节数、IRQ 和最后一个 IDR 的 libavcodec 解码，未逐帧解码全部 P 帧，也未验证实时网络播放器。H.265 和 GPU 叠加只完成短测。

## 外设与共享资源

**外设能持续工作，应用还需要判断数据是否及时、是否可信。** 距离有测量状态，声音有回声，网络与写卡偶尔要等很久。对时间敏感的线程应避免同步等待这些任务。

### ToF 与视频时间关联

[VL53L5CX 记录][tof]来自 I²C2 400 kHz、地址 0x29，ID F0 02。ST ULD 初始化装载易失固件约 2.22 秒。连续模式 8×8 约 15.08 Hz，平均读出 5.80 ms，4×4 约 60.28 Hz，2.55 ms。自主模式两档约 10.25、29.38 Hz。约 0.5 ms 间隔轮询就绪，未确认独立 INT 线。

长测读出 P99 6.015 ms，最大就绪间隔 71.277 ms，status=5 的格点占 83.70%，不能用无跳帧来证明每格有效。

[叠加实现][overlay]选择相机时间戳之前最近一次已读完的深度帧，只将 status=5 且距离为正的格点映射到左上角 256² 亮度块。初版丢弃了比相机帧稍晚的样本，抽检年龄最高约 525 / 792 ms。

用 MSG_PEEK 留给下一帧后，AVC / HEVC 各 180 帧，最大年龄分别 66.218 / 67.149 ms，均无缺帧。解码关键帧 64 个格心亮度最大差均为 1。

[叠加数据][video3]证明时间关联和显示路径，曝光、测距积分、不同设备时钟及相机内外参仍未对齐，不能据此把距离投影到目标框。

### 音频

TLV320AIC3104 在 I²C2 的 0x18，I²S0 使用双向 DMA，ALSA 卡 1 对应模拟音频，卡 0 为 HDMI。双路 S16_LE 在 16、44.1、48、96 kHz 及 48 kHz S24_LE 有短录验证。镜像提供增益、AGC、ADC HPF 与混音路由。串行写播放管道曾造成约 199–224 ms overrun，改用并行录放后短测通过。

长测 period 512 帧、buffer 4096 帧，检验的是连续性。[首轮音频][base] · [联合脚本][runner]

[声学试验][echo]每次播放约 1.6 秒低幅已知信号。48 kHz、四个 period 缓冲，period 为 128 / 256 帧时，参考相关峰约 36.9 / 41.2 ms，含软件启动与声路。左右差约 1 样本，短窗口内峰位无漂移。做过 GCC-PHAT、延迟求和与差分，未用已知角度、麦距和双讲条件验收定位或波束成形。

[衰减数据][audio]用带限并降至 16 kHz 的信号比较后半段残差。合成双径下 SpeexDSP 512 抽头和 NLMS 128 抽头分别降低 28.77、38.32 dB。实际 128 帧组两路分别只有 0.136 / 0.177 dB 和 0.688 / 4.24 dB。前者约占一核 0.46%，Python NLMS 约 14%。总残差包含环境噪声，暂不把结果当作已可用的回声消除。

### 网络与存储

#### Wi-Fi

AIC8800、5 GHz、关闭省电，早期单连接 TCP 6 秒板发 / 板收约 145.9 / 174.4 Mbps。

[早期 UDP][udp]按 25 ms 等待统计，超时包含迟到回复。

长测使用[固定节拍回显][traffic]，每秒 100 个 1,400 B 包。RTT 中位 / P99 / P99.9 / 最慢为 1.904 / 13.212 / 46.562 / 376.340 ms。53 个超过 100 ms，去掉首分钟仍有 222.66 ms 峰值。全部收齐不代表按时交付，且未用相机码流做网络压力源。

#### Wi-Fi 重调谐与蓝牙共存

`4021000.sdmmc` 对应 Wi-Fi 的 mmc2，系统 SD 在 `4020000.sdmmc` 的 mmc1。长测一次 `wait dma hold bit clear timeout` 与 CMD19 重新调谐重叠，随后选出相位、链路在线。监测器对这一特定错误仅允许单次记录后继续，重复、掉线或其他高等级错误仍停测。最慢 UDP 在此之前，不能归为同一原因。

旧 hcitool 被动扫描设置失败。BlueZ 扩展发现记录 165 个广播事件，前、中、后各 20 秒均收到 2,000 个回包，P99 为 29.57 / 48.85 / 28.80 ms。无线环境波动大，未验证手柄延迟或蓝牙音频。[共存对照][radio] · [监测逻辑][monitor]

#### 存储

SD 高速 50 MHz、4 bit。[独立 128 MiB 文件测试][disk]顺读 22.56–23.03 MiB/s，4 KiB 随机读 2030–2252 IOPS。首组顺写含同步 15.01 MiB/s，最慢单次写 519.53 ms。

长测每 100 ms 直读一次，P99 / 最大 3.509 / 8.267 ms，每 3 秒写入并同步一次，10.855 / 148.616 ms。

早期 journal 有异常提示，轮转后及结束时当前文件校验通过，尚无对应块错误证明根因。不要让同步落盘阻塞周期线程。[原始包][raw3]见 `disk-write.log`、`sdio.txt` 和 `restored.txt`。

### 内存与热约束

NSI 按 BSP 的 KiB / 100 ms 折算十进制带宽。`steady` 约每半秒采 100 ms 窗口。NPU、VE2、G2D、CSI、GPU 端口中位分别约 5579、311、104、93、33 MB/s。DMA 控制器同时服务串口、I²S、TWI。

[早期独立并发][bandwidth]的 YOLO 单跑总计 7.54 GB/s，叠加 GPU、G2D 小图网络和视频后约 8.44 GB/s，YOLO 调用均值从 27.40 增至 29.44 ms。两组工作量不同，无法单独扣出 GPU 对 NPU 的干扰，端口流量也不能当成可用 DDR 峰值。

[热记录][thermal]中八核不限频满载 25.764 秒达到 82.187°C，触发自设停止线，未完成的周期文件为空。两簇限 1.404 GHz 的同类试验运行约 51 秒，峰值 65.162°C。

31 分钟复测即使限制到 1014/1196 MHz，距 82°C 也只剩 **1.642°C**。这条线属于实验监督阈值，不等于芯片温限。不能从忙碌率或频率推算瓦数、电池续航、自然降频点或封壳后的持续能力。

板上还枚举到 GPIO 控制器、三组各十通道 PWM、UHID/HIDP 等资源。该镜像下未见 SPI master 或 spidev。节点存在与否不足以判定 HAT 引脚可用性、实际波形或复用冲突，未驱动这些扩展接口。[资源清单][inventory]

## 架构选择与未决边界

主线单线程同步读算写，不强制绑核。若选择实验中的 A76 策略布局，需共同评估调频、IRQ 归属、反馈年龄和超期。

|需求|有证据支持的起点|改变方案前要回答的问题|
|---|---|---|
|确定性控制|控制线程每 20 ms 读取舵机与一份 IMU 快照，同拍计算并提交目标，PDB 处理本地采样|如何安排策略与通信，控制最坏延迟和数据年龄|
|可变长度通信|TX DMA、循环 RX DMA 和协议完成检查|线端时序、方向切换、错误短帧和跨帧恢复能否覆盖实际业务|
|持续视觉|ISP 处理成像，G2D 缩放，按复制与等待成本选 NEON 或 GPU，VIP 负责整帧检测，VE2 编码|换驱动或布局后需核对图案、颜色、同步和解码。增加网络时需重新评估排队与帧龄|
|外设和后台工作|优先用 A55 承担音频、ToF、网络、异步日志，以有界缓冲隔离背压|几何、声学、真实网络时限及存储突发是否满足应用，传感器原始观测按 [PDB 文档](PDB.md)解释|
|平台替换与寿命周期|优先保留现有 PREEMPT 和 SCP，按实际负载选择频率与核分配|RT 缺少启动和回退实证，E902 缺少管理功能共存条件，成品仍缺带载、供电、散热和闭环验证|

这些选择是后续重构的比较基准。若控制模型、外设或功耗目标改变，允许重新分工。比较时同时报告输出正确性、实际更新频率、尾延迟和热条件，避免用孤立峰值或短测零错误代替系统验收。

## 术语速查

|时间与调度|在本报告中的意思|
|---|---|
|实时性与超期（deadline miss）|实时性看工作能否赶上截止时间。1 kHz 试验每 1 ms 安排一拍。从计划起点到核对完输出，用时达到或超过 1 ms 就记一次超期。|
|P50、P99、P99.9 与长尾|将耗时从短到长排列。P50 是中位数，约 99% 的样本不超过 P99，约 99.9% 不超过 P99.9。少数特别慢的样本形成长尾，要结合最大值和超期次数看。|
|延迟、吞吐量与流水线|延迟是单件工作从开始到完成的时间，吞吐量是单位时间完成多少件。流水线让不同阶段同时处理不同帧。FPS 表示每秒帧数，Hz 表示每秒周期数。|
|CPU affinity、IRQ affinity|亲和性规定线程或中断可以在哪些核心上运行。IRQ 是硬件发出的中断请求。移动应用线程不一定会移动负责接收数据的中断。|
|DVFS、调频域、governor|系统随负载调整电压和频率。共用频率的一组核心属于同一调频域。governor 决定何时请求变频，执行切换的核心可能短时来不及处理别的工作。|
|FIFO、锁页与 PM QoS|调度中的 FIFO 是按实时优先级和就绪顺序安排线程的策略。锁页使相关内存驻留，PM QoS 可以请求限制唤醒延迟。三者都不能独立保证按时完成。|
|PREEMPT_RT|调整 Linux 内核抢占、锁与中断处理方式的实时化方案。本报告的实机数字来自普通 PREEMPT 内核。|

|计算与图像|在本报告中的意思|
|---|---|
|NEON / SIMD|一条 CPU 指令同时处理多个数。例如把相邻像素一起做颜色转换，免去提交到另一设备的开销。|
|FP32、FP16、INT16、UINT8|前两种是 32 位、16 位浮点数，后两种是 16 位有符号整数和 8 位无符号整数。量化把数值映射到较少的表示，需检查误差是否可接受。|
|FMA、GFLOP/s、Sobel|FMA 把乘法和加法合为一次运算，表中按两个浮点操作计。GFLOP/s 表示每秒十亿次浮点操作。Sobel 利用邻近像素的亮度变化找边缘。|
|NPU、推理与 NMS|NPU 是神经网络处理器。推理是用训练好的模型处理新输入。目标检测后，非极大值抑制（NMS）从重复框中筛出更可信的结果。|
|ISP、G2D、VPU|分别处理相机成像、二维图像操作和视频编解码。三个单元分工后，CPU 仍要负责提交任务和管理缓冲区。|
|NV12、RGB、stride|NV12 将亮度和交错的颜色信息分面存放，RGB 用红绿蓝表示颜色。stride 是相邻行起点的字节间隔。图像宽高不能单独决定每个平面的起点。|

|通信与内存|在本报告中的意思|
|---|---|
|PDB、IMU、ToF|PDB 是连接传感器和舵机总线的底层板。IMU 测量运动相关的惯性量，ToF 测距传感器提供分区距离。|
|TX、RX|TX 表示发送，RX 表示接收。发送端收到 DMA 完成通知，只能说明发送缓冲可复用，仍需等待对方的完整回复。|
|UART、FIFO、CRC|UART 是串行通信接口。串口里的 FIFO 是按先后顺序存取字节的有限缓冲区，来不及读取会溢出。CRC 用来检查收到的帧是否损坏。|
|DMA、DMA-BUF、fd|DMA 负责搬运数据。DMA-BUF 让 Linux 设备共享缓冲区，程序可以传递文件描述符 fd 来指向它。共享后仍要协调读写时机。|
|零拷贝|需要说明省掉了哪一次复制。这里能证明部分路径不经 CPU 复制整帧，不能证明驱动内部没有额外搬运。|
|全双工与 xrun|全双工指同时录音和播放。音频缓冲溢出或来不及补充会出现 xrun，零 xrun 只说明这段时间没有记录到此类中断。|
|IPC、SRAM|IPC 指不同执行端之间传递信息。ARM 与 E902 实验用片上静态存储器 SRAM 存数据，用消息箱通知对方读取。|

## 证据索引

永久链接按记录产生时的提交固定。原始包是筛选后的数值、退出码和诊断记录，未将私人音视频、实验程序或构建产物复制到主线。

### 基础能力与 CAM2 实拍

[提交 `46c68af328ef39eaef92b7fbf31d9aafc33763c7`][rev1] · [平台基础测量][base] · [CAM2 实拍][live] · [复现手册][repro1]

- [基础包][raw1] 353 项，对应[基础统计][analysis]。八核满载停测留下了空文件 `rt-cpu-7-1000-1-1.csv`。
- [实拍包][raw2] 134 项，对应[实拍统计][live-analysis]。冷启动超时组在 `timeout/policy.rt`。

### 联合负载与底层机制

[提交 `dbba2c4f76ad87997324c91b320b77bd899dff28`][rev3] · [联合负载][deep] · [UART / RT / E902][platform] · [视觉与计算][vision] · [复现与恢复][repro3]

[深度包][raw3] 550 项，见[归档统计][report]。`steady/` 为完整复测，`soak/` 为中断组，`fifo16.uart`、`opp-*.events.csv`、`*.code` 保留故障依据。原始图表可单独查看[并发时序][timeline]、[算子耗时][compute-fig]与[串口延迟][serial-fig]。

### 主线专项文档

[Orange Pi 驱动](ORANGEPI.md) · [PDB](PDB.md) · [直连协议](PROTOCOL.md) · [在线升级](IAP.md) · [机械测量](measurements/mechanical/README.md)

[rev1]: https://github.com/BGzEroll/DuckBuddy/tree/46c68af328ef39eaef92b7fbf31d9aafc33763c7/lab
[rev3]: https://github.com/BGzEroll/DuckBuddy/tree/dbba2c4f76ad87997324c91b320b77bd899dff28/lab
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

[trend-img]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/timeline.png?raw=true
[compute-fig]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/compute.png
[compute-img]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/compute.png?raw=true
[serial-fig]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/serial.png
[serial-img]: https://github.com/BGzEroll/DuckBuddy/blob/dbba2c4f76ad87997324c91b320b77bd899dff28/lab/results/deep/serial.png?raw=true
