# 深度实验复现与恢复

在仓库 lab/ 目录操作。[上轮手册](../REPRODUCE.md)描述只读资料、工具链、镜像用户和原始依赖。SSH 通过本机已有配置认证，目标以环境变量 BOARD 指定，主机端不要把凭据写入脚本。请保持独立测试窗口，先确认没有任何控制程序和在途授权。

## 离线复核

```bash
.venv/bin/python next/report.py
.venv/bin/python next/plot.py
tar -tJf results/deep/raw.tar.xz
tar -xOJf results/deep/raw.tar.xz fifo16.uart
mkdir -p build/next
g++ -std=c++17 -O2 -Wall -Wextra -fsanitize=address,undefined next/wire.cpp -o build/next/wire
build/next/wire
```

复核使用上轮 Python 依赖和中文字体。次序按文件名，与运行顺序无关。原始包只含筛选后的数值、退出码和诊断。UART 输入数据只用于校验完整回复，不导出新的姿态或轴值。镜头、麦克风及编码数据只在板端内存中处理，检测后处理只保存候选和保留数量。公开狗样张用来检查分类输出。

## 工具链

开发机需 glslang-tools、spirv-tools、u-boot-tools、qemu-user 和上轮的 AArch64、RV32 编译器。开发板需要 OpenCL、EGL、GLES、Vulkan loader、FFmpeg 开发库、SpeexDSP、NumPy 和 Pillow。板上的 Vulkan、GLES 和 EGL 头文件由开发机提取发送。系统本身已有 GPU 用户库，不替换。新 NPU 模型使用 ACUITY 6.30.22 和 PID 0x1000003B。开发机内存紧张时要给 gen_nbg 留出交换空间。Docker 仅挂载合成样本目录并禁网。蓝牙对照还使用 BlueZ 的 hcitool 和 bluetoothctl。请先核对开发板 /tmp 可用空间，长测每轮约写入 90 MiB 观测数据。

```bash
./deploy.sh prepare
./convert-all.sh
./deploy.sh send
./next/edges.sh
./next/setup.sh
./deploy.sh run ./next/guard.sh
```

用完测试数据再重复部署。测试来自专用的 /tmp/db-lab 目录，临时服务要求这个路径。以下命令在板端该目录运行。测试期间不要切换驱动、休眠或重启。

## UART

必须是相同 PDB 固件和项目覆盖层。启动条件由上轮 sandbox.sh 设置。guard.sh 检查三个用户服务、进程、设备占用、覆盖层、标志和模块模式。真实通信只允许 INFO 和 IMU，空载荷、单请求在途、CRC 和序号通过才发下一笔。未收到合法完成帧时进程退出，不使用循环重试。对照工况可能复现缺帧，后续操作前先核对总线、驱动和计数。

```bash
sudo ./next/matrix.sh
sudo ./next/module.sh 3 0 0 python3 -m next.uart demo 4 6 100 1000 4096 dyn
```

module.sh 的前三项参数依次为 RX 模式、FIFO 水位编号和 CPU 探针周期 µs。模式 0 为 UART 中断，2 为单次定长 DMA，3 为 BMODE 循环；模式 1 为已知有重复字节的对照。水位 1、2 分别对应 1/4、1/2；DMA 用 0。定时探针为 0 时关闭。next.uart 的参数为标签、IRQ 核、调用核、频率、IMU 次数、read 最大长度和调频。已知失败的 fifo16、fifo32 使用模式 0、水位 1 或 2、探针 40、两个核均 6、100 Hz、动态调频。irq4、irq7 只迁移 IRQ。早期试验 dma-probe 和 dma4 是大环 residue 轮询失败记录，生产候选已移除轮询实现，保留原始值和诊断。驱动不会给其他事务推断响应长度。

## 整机与 31 分钟稳定性

在开发机通过 `python3 udp.py echo "${BOARD#*@}"` 开启仅回复本板的回显，空闲 60 秒会退出。测试前确认 G2D 初始状态，若未加载，在板上临时 `sudo modprobe g2d_sunxi`。将下列 HOST_IP 替换成开发机 LAN 地址。每个标签单独使用一个目录，保留失败结果。

```bash
sudo ./next/run.sh vk5 22 5 avc vk 1 "$HOST_IP"
sudo ./next/duration.sh steady 1860 5 avc vk 2 "$HOST_IP"
```

参数为标签、策略时长、视觉调度核、编码、预处理、调优模式和开发机回显地址。0 保留动态调频，1 为满频起步，2 从开始就限制 A55/A76 为 1014/1196 MHz。短测还使用 vk6、dyn5、neon5 和 hv5，分别换成 6 号核、关闭调优、neon、hevc。调优时设置两个簇 performance，CPU7 执行模拟策略，CPU6 负责只读端点。UART IRQ 设为 4，BMODE 回调由 DMA 控制器 IRQ 实际负责。ISP、VIN 和 SD IRQ 放 1，媒体和 I²C IRQ 放 2，非绑定 workqueue 掩码 3f。策略预热后锁页、FIFO 60，UART FIFO 50。应用级亲和性不能完全隔离每 CPU 内核工作。

长测在临时 systemd 单元运行。检查 `systemctl is-active duck-research-steady.service`、data/steady.csv、next/data/steady 下各项增长和 done.json。全部 rc 为零且 early 为空才符合进程检查。温度达到 82°C 或出现高等级内核错误会中止。整机脚本对 4021000.sdmmc 单次指定重调谐错误单独记录并检查 wlan0，二次出现、掉线或其他错误仍停。报告必须列出该错误，不能把有错误的运行标为驱动无异常。完成前不要停止回显。需要中断时用 `sudo systemctl stop duck-research-steady.service`，待其退出后执行下文恢复检查。

仅当使用 duration.sh 的模式 1 时，额外启动温度监督，退出后恢复原频率上限。初次实测在运行中加入监督，第三次限频依据第二次后仍逼近 80°C 的观测手动设置；复现脚本将最后一次动作也纳入自动监督，分段时刻取决于温度，不保证与归档相同。未关保护或改供电。

PCM 采集写入 /dev/null，播放持续数字静音。UDP 为固定 1,400 B 载荷，每秒 100 次。只操作新建的单个临时文件，每 100 ms 一次 64 KiB 直接读，每 3 秒追加并同步 64 KiB。不能替代另行进行的饱和读盘测试。UDP、UART、相机均适当延长运行。ToF 初版按 15×(秒数+10) 采集，旧数据仍按旧计数检查。当前按 15.3×秒数向上取整后再加 150 帧，预留实测自由运行的频率差和收尾时间。周期线程预分配内存，退出时批量写出，运行中 period 文件可以为空。相机和传感器的行数各自包括启动与收尾，不能除以策略时长求 FPS。

## 其他工况

```bash
sudo python3 -m next.gpu.test memory compute parallel
sudo python3 -m next.gpu.recheck
sudo python3 -m next.gpu.test mirror match bits packed
sudo python3 -m next.models
python3 -m next.models dog | build/vip /opt/yolov5/model/yolov5.nb --dog 0 10
sudo python3 -m next.overlay
sudo ./next/audio.sh 256
sudo ./next/audio.sh 128
sudo ./next/disk.sh
sudo ./next/disk.sh opp
sudo python3 -m next.radio "$HOST_IP"
```

每项单独运行。对已知返回非零的导入探针，先通过 `ulimit -c 0` 关闭进程 core dump。memory 的 eglcl 在本镜像用户库中曾两次崩溃，复查时只运行隔离测试进程。recheck 加参数 rounding 可只跑舍入对照。单独实拍对照使用 `sudo python3 -m next.visual cache5:5:avc+yolo+pipe+vk:120 cache6:6:avc+yolo+pipe+vk:180 neon6:6:avc+yolo+pipe:180`。文件名与历史组重复前先回收。独立 NEON 测试使用其他标签避免和整机 neon5 的温度及启动日志重名。初版 real-avc、real-hevc、grid-avc、grid-hevc、soak 数据反映修复前行为，当前程序已更新。

disk.sh 要求 /var/tmp/duck-lab-io 不存在。opp 组默认大核调频器为 schedutil，在原内核下装入只读时间戳模块 duck_freq，补做 6 组 15 秒对照。受控组通过 userspace 调频器请求现有 780 和 2002 MHz，不改 OPP 表和保护阈值。结束确认 policy6 恢复 schedutil 且模块已卸载。无线对照先启动开发机 UDP 回显，控制器应处于上电、空闲、未发现设备的状态。旧 hcitool lescan --passive --duplicates 路线设置参数失败。当前使用 bluetoothctl --timeout 23 scan le 和 btmon 计数，结束后检查停止发现，不配对或建立连接。

每次音频实验有约 1.6 s 低幅参考信号，采集仅在内存使用。只想测算法可用 `python3 -m next.echo sim`。overlay 需要摄像头和 ToF 空闲，使用局部 Unix socket，不输出视觉内容。单独做 GPU 测试时不要并发执行其他套件，避免混入外部 IRQ。GPU 和模型矩阵中每个用例独立计时和核验。浏览每组 .code 和 .log，不把返回非零的条目并入成功结论。

完成后在板上执行 `sudo ./next/collect.sh`。开发机可用以下命令回收。除默认收集项外，归档含独立枚举和失败诊断、RT 依赖和 SCP 模拟输出以及已脱敏的恢复状态。板端若只跑单项，用对应目录或子进程输出复核，完整表格依赖整组数据。

```bash
mkdir -p build/phase2
ssh "$BOARD" 'cd /tmp/db-lab && tar czf - next/data' | tar xzf - -C build/phase2
.venv/bin/python next/report.py build/phase2/next/data
.venv/bin/python next/plot.py
```

检查隐私后，用 `.venv/bin/python next/dataset.py 目录` 重新归档，默认覆盖 results/deep/raw.tar.xz。避免用不完整重跑覆盖当前记录。

## 启动与恢复

先按首轮手册完成 rt.sh、rt-extras.sh、verify-rt.sh。再运行 next/rt_fetch.sh、next/debug_kernel.sh 和 next/trace_stage.sh，检查 build/next/rt 与 build/next/rt-trace。它们仅生成离线包；[人工回退条件](PLATFORM.md)未满足时不进行切换。E902 模拟用 `./next/scp/build.sh`，无需打开板端加载器。

实验驱动仅运行时替代，module.sh 退出即按当前内核从 extra/pdb_uart.ko 恢复。观察 /sys/module/pdb_uart/refcnt 为 0，核对原驱动文件哈希、IRQ、调频、PMU、workqueue、PCM 服务和相机占用。如果因系统异常导致未还原，先确认没有客户端和运动入口，再由原有 select-uart7 arm 恢复专用驱动。只卸载本轮临时加载且空闲的 G2D。动作服务保持停用，禁止拿常规运动程序代替只读探针。
