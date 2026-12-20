# A733 实验复现手册

[新一轮复现与回退](next/REPRODUCE.md)另列 UART7 试验模块、Vulkan、NPU、整机长测和可观测 RT 构建。

从仓库的 `lab/` 目录执行。读归档无需板卡、原作者资料或供应商二进制。所有原始测试在同一块板的 6.6.98-sun60iw2 上运行。实验内核只在开发机编译。

**相机恢复后的新增实验**见 [CAM2 复现步骤](live/README.md#复现)。新版 vin 还需要板上 CedarC、libavcodec、libavutil、OpenCL 和 VIPLite 的头文件与库。

## 从归档复核

Debian 13 x86-64、Python 3.13。绘图使用 Noto Sans CJK SC，若系统未识别字体，可把 Regular OTF 放到 build/NotoSansCJKsc-Regular.otf。

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python analyze.py
.venv/bin/python verify.py
tar -tJf results/raw.tar.xz
tar -xOJf results/raw.tar.xz ipc-1.csv | head
```

[统计程序](analyze.py)默认读取 [raw.tar.xz](results/raw.tar.xz)。[一致性检查](verify.py)校验两轮推理中断与硬件计数、核间交换数量、周期样本、并发编码帧数和交替输出。可在新的目录使用 `.venv/bin/python analyze.py build/latest/data build/report`。汇总只取数字行，保留原始日志和异常结果，空文件没有统计值。图表按完整数据生成。

|记录|含义|
|---|---|
|rt-工况-核心-Hz-调度-锁内存.csv|纳秒，policy 0/1/2 对应普通、FIFO、RR。全核掩码写作 0-7。汇总延迟与抖动为 µs，P99.9 用线性插值，小样本不外推|
|cpu、capped、reserve、io、io2、idle2|首次八核热停止、限频八核、限频七核留 CPU7、两轮读盘、空载复测。首轮 cpu 的 1 kHz 测量被停止，保留空文件|
|sd0–5、place0–5|见 io-affinity.txt 和 placement.txt。后者最后一列只记录结束时的读盘线程所在核|
|first/、vip-*、ort-*、queue-*|默认 1 条标定与 48 条复测，后缀 0/1 为同步或异步提交后立即等待。nets.csv 延迟为 µs，cpu_pct 以单核 100% 计。检测固定输入无参考值，原始误差占位零不参与统计|
|mixbase、mixirq、mixlittle、mixfull、sustain、policy|逐组启动参数见日志。前四组 status 的布尔值在顺序等待各进程时采样，False 也可能是正常结束。最后两组改为周期结束时统一快照。末列为退出码，视频 2 表示未收齐或总线未正常结束|
|video-*、drain-*、audio*、acoustic、vin、camera|合成视频、排空、音频统计及探测失败。音视频原始内容未落盘。video.csv 的 fps 按首末输出间隔，wall_fps 含启动和结束等待，CPU 占比含合成源|
|thermal.csv、bandwidth.csv、compute.csv|温度 °C、频率 MHz、全机 busy 百分比。NSI 分端口读写合计 MB/s。compute 的主延迟为 OpenCL 内核或 G2D 后的推理，单位 µs|
|tof-*、imu-*、udp*、tcp-*、ipc-*|距离 mm，状态原值。IMU RTT 为 µs，原始姿态和时间戳见 CSV 表头。UDP 汇总单位 ms，TCP 原始单位 bit/s，IPC 时间 µs、双向 MB/s|
|inventory、resources、cache、dma、kernel、dtc、restored、artifacts|环境、芯片寄存器、DMA 分配、构建核对、设备树警告、恢复和文件哈希。移除日志中的终端颜色与部分地址，原始测量值保留|

## Debian 开发机

实测工具为 GCC 14.2 AArch64、riscv64-unknown-elf-g++ 14.2、GNU make、DTC、Docker。依赖可用以下命令安装。模型标定期间容器内 gen_nbg 曾被 OOM 终止，表现为 `Fatal model generation error: 35072`。6 GiB 开发机额外提供 4–5 GiB 临时交换空间并串行转换后通过，复测结束已卸载。Docker 导入、完整内核和编译中间文件需要额外磁盘空间。

```bash
sudo apt-get install gcc-aarch64-linux-gnu g++-aarch64-linux-gnu gcc-riscv64-unknown-elf binutils-riscv64-unknown-elf make bc bison flex libssl-dev libelf-dev device-tree-compiler kmod python3-venv fonts-noto-cjk git curl xz-utils unzip iperf3
export BOARD='user@board'
./deploy.sh prepare
```

替换 BOARD 为本次 SSH 目标，不将访问凭据写入代码。开发机需要可用的 Docker CLI 和 daemon。prepare 下载板端现有 headers 包并校验，读取内核配置，拉取[香橙派 BSP](https://github.com/orangepi-xunlong/linux-orangepi/tree/2ac08e8c7cdc28abbdc5c9a9dd812f887ae9c79f)，构建缓存探针、相机试验驱动、IPC 加载器、ARM 测试和 E902 固件。headers 内工具面向 x86-64。GCC 与原 BSP 的 11.2.1 不同，编译有提示。单独运行 `make -j4` 依赖本地只读的 `../资料/DuckBuddy/tof/vendor/`，另需 `../资料/DuckBuddy/policies/alpha_stand.onnx` 才能生成策略用例。原资料及 SDK 未纳入 Git。

### 模型编译与部署

1. 使用[Radxa 的 A733 ACUITY 环境说明](https://docs.radxa.com/en/cubie/a7a/app-dev/npu-dev/cubie-acuity-env)指向的[全志公开归档](https://netstorage.allwinnertech.com:5001/sharing/Mh23BhPHq)。解出 docker_images_v2.0.x 内的 ubuntu-npu_v2.0.10.2.tar.zip。此次内层 ZIP 的 MD5 为 `170bb054e5fc78cb70d91dd6a2fc9397`，与包内清单一致。用 `unzip -p ubuntu-npu_v2.0.10.2.tar.zip | docker load` 导入即可，不需要安装归档中的旧 Docker。
2. 在 lab 下运行 `./convert-all.sh`。使用 ACUITY 6.30.22、IDE 5.11.0、VIP9000NANODI_PLUS_PID0X1000003B。容器只挂载 build/models 且禁用网络。[模型生成](models.py)固定种子 733，ONNX → JSON/data → 量化或浮点导出 → NBG。可用 `ITERATIONS=1` 单独复现首轮，之后恢复 48 条。首轮和复测共用输出路径，复测前先回收首轮数据。分类样例来自[ai-sdk 指定提交](https://github.com/ZIFENG278/ai-sdk/tree/fc90006d0f6569da2f6726c2d8395877686f5aca)，使用 v3 的 NBG。实际 SDK 和生成文件在开发机 build、Docker 中保留。
3. `./deploy.sh send` 上传白名单文件到板端 /tmp/db-lab 并本地链接。板上依赖 g++、ALSA 工具、Python 3 和 NumPy、GStreamer 1.26.2 与 Allwinner OMX、OpenCL、AWIspApi、libNBGlinker、libVIPhal。ORT 使用作者镜像 robot 目录的 1.28.3 ARM64 包，可通过 ORT 指向另一个安装目录。板端有 /opt/yolov5、/opt/vpm_run。曾只链接 libVIPhal，缺少 vip_init 等符号。镜像中这些入口在 libNBGlinker。
4. 板端按本镜像的 orangepi 用户、UID 1000 和 PDB 专用驱动设计。先核对设备树、服务和实际接线，再在板上执行下述分组。实验没有启动机器人程序的步骤。

### 板端分组

```bash
./deploy.sh run ./sandbox.sh install
./deploy.sh run ./board.sh inventory
./deploy.sh run ./board.sh timing
./deploy.sh run ./board.sh inference
./deploy.sh run ./board.sh media
./deploy.sh run ./board.sh tof
./deploy.sh run ./board.sh audio
./deploy.sh fetch
```

每组单独执行，默认使用现有网络连接。分组会覆盖同名测试记录。首次部署需要板上用户有 sudo 权限。若重复安装，先回收 data，避免混用不同时期数据。capture 只在内存分析，音频组有两次低音量短参考信号。timing、policy 组独占创建 128 MiB 的 /var/tmp/duck-lab-io，测试结束移除。分组调用 [suite.py](suite.py) 有界运行，监测温区及新增高等级内核日志。82°C 为本次软件阈值。保留内核保护。首轮不限频八核触发停止，常规脚本已改为限频运行。出现电源或温控异常时停止试验。监控无法检测所有瞬态压降。

网络复现时把 BOARD 写为用户名加数字地址，开发机使用 iperf3 单次服务。另开终端执行 UDP 回显，板端只向该开发机发送固定测试字节。echo 空闲 60 秒退出，若长时间没有启动测试需再启动一次。

```bash
./network.sh
python3 udp.py echo "${BOARD#*@}"
```

在第二个开发机终端进行联合实验。先设 BOARD，再取得到板卡所用的开发机地址。

```bash
HOST_IP=$(ip -4 route get "${BOARD#*@}" | awk '{for(i=1;i<=NF;i++)if($i=="src"){print $(i+1);exit}}')
./deploy.sh run ./board.sh mixed "$HOST_IP"
./deploy.sh run ./board.sh policy "$HOST_IP"
./deploy.sh fetch
.venv/bin/python analyze.py build/latest/data build/report
```

只读 IMU、相机和 E902 单独运行，不随上述分组自动执行。

- **IMU**。只在软件运动路径已隔离、总线空闲并确认是[当前 PDB 协议](../docs/GATEWAY.md)时，在板上实验目录直接运行 `sudo ./imu.sh` 或 `sudo python3 imu_compare.py`。前者复现默认配置，后者临时调 IRQ 和频率。没有合法完成帧即停止，检查总线和累计异常计数后再决定下一次独立试验，不能自动重试。不要运行仓库中包含舵机访问的其他台架程序。
- **相机**。无 video0/8 且 media 节点空闲时，`sudo ./camera.sh` 临时加载延时探针，退出回到原始模块。CAM2 已恢复，有设备时不要运行重载脚本。可直接运行 `timeout 10 build/vin 0 1920 1080 30 60` 或把索引改为 8。比较实际返回格式、序号、驱动时间戳标志、曝光、增益和 Y 均值。未确认时间源时不要直接减去驱动时间戳。
- **E902**。严格按[项目资源说明](../docs/E902.md)核实同一镜像、未占用消息箱、受保护的 SRAM 和 PDB 模块，无挂起或重启任务。低温、空闲、无动作的条件下执行 `sudo ./ipc.sh 1`。通过独立文件 duckbuddy-lab.bin 和临时驱动加载，原厂 SCP 恢复由关闭和解除映射触发。完成后核对 r-apbs1、pdb-uart7、内核消息和固件哈希。不得在接管窗口内重启、休眠或切换电源。

## 实验内核的离线构建

先完成 prepare。以下步骤只在开发机 build/bsp 内操作，额外模块安装到 build/stage。该源码目录会打上 RT 补丁，重新开始建议使用新的实验构建目录。

```bash
./rt.sh
./rt-extras.sh
./verify-rt.sh
```

内核来源为 Orange Pi 的 orange-pi-6.6-sun60iw2 分支。板端构建时间早于采用的公开源码提交，无法证明逐字节同源。[kernel.org 归档](https://cdn.kernel.org/pub/linux/kernel/projects/rt/6.6/older/)在 6.6.98 两侧提供 6.6.97-rt57 与 6.6.99-rt58。后者在指定 BSP 通过 git apply --check。保留 250 Hz，开启 PREEMPT_RT、禁用 DWARF、加入独立名称。分离输出构建曾循环生成 auto.conf，使用独立源码目录内构建成功。

产物为 `build/bsp/arch/arm64/boot/Image`、Allwinner Zero 3W DTB、319 个标准模块和额外的 UHID、pdb_uart、PowerVR。PowerVR 24.2@6603887 使用 [Makefile 补丁](pvr.patch)，解决 GNU make 的 .SECONDARY 与 .NOTINTERMEDIATE 冲突。指定 LICHEE 工具链并重建打包机遗留的绝对链接。322 个模块 vermagic 一致，depmod 对 System.map 未报未解析符号。设备树仍有 39 条 DTC 警告，见压缩包 dtc.txt。将板上四个实际覆盖层分别离线应用于现有和新 DTB，排序反编译后只发现 UART8 时钟项不同。内核镜像和 SDK 体积较大，Git 中存构建脚本、补丁和校验记录。

没有在板上试启动。不可直接把现有 BSP 模块混入实验内核。后续需独立启动卡或可回退启动项、串口日志、匹配 initramfs 和固件、启动前检查模块依赖，再验证存储、网络、加速器、温控、SCP 和所有延迟工况。

## 恢复与隐私

- [sandbox.sh](sandbox.sh) 在机器人用户的 robotd-dev、lifed-dev 和 padd-dev 服务目录留下 no-motion-lab.conf，要求一个默认不存在的运行时标志。三项此前就处于禁用，实验结束仍禁用。若需撤销本次附加条件，运行 `./deploy.sh run ./sandbox.sh remove`。它只移除新增的三个文件，不启动任何服务。语音配网占用声卡时由 [pcm.sh](pcm.sh) 临时停用并恢复，系统网络服务保持运行。
- 实时配置只在进程及测试窗口有效。复核 [restored.txt](results/restored.txt) 中两域 governor、最高频率、IRQ 掩码、NSI 计数周期和驱动。板端工具与数据在 tmpfs，重启会清空。没有覆盖启动配置、唯一内核或原设备树。
- 回收文件默认位于被 Git 忽略的 build/latest。发布新记录前检查内核日志、设备标识、网络地址和用户名。本次未归档密钥、密码、环境音频、相机图像、固件副本或原作者模型。
