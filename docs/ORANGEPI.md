# Orange Pi Zero 3W 直连

适用 6.6.98-sun60iw2 原厂 BSP、A733 UART7 (07080000h)、PL2/PL3、HAT 和原厂 SCP。旧 overlay 强制的 16666667 Hz 已删除，新 overlay 只启用 UART7 并指定 tx 和 fake_rx。开机由 BSP 初始化 R-APBS1 到 24 MHz，驱动检查时钟、写 DLL=3、DLH=0 并读回。16 倍采样对应 500000 bps。不在运行中切换共享时钟、全局 PLL 或接管 E902。

## 安装

必须先备份原 DTB、overlay、启动配置、模块、脚本及服务。检查整机固定、原作者运动服务禁用、无其他打开者、历史事务已确认。本轮板端已安装。不要在活动会话中替换模块。

```bash
# 开发机。在 KDIR 中解包与板上版本相同且含 x86-64 构建工具的 BSP 头文件
make -C code/orangepi/driver ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- KDIR="$KDIR"
mkdir -p code/orangepi/build
dtc -@ -I dts -O dtb -o code/orangepi/build/pdb-uart7.dtbo code/orangepi/driver/pdb-uart7.dts
make -C code/orangepi -j4 CXX=aarch64-linux-gnu-g++
```

把模块、dtbo、select-uart7、pdb-uart7.service 复制到板端独立目录，核对 uname、vermagic 和哈希后在该目录执行。原 /boot/orangepiEnv.txt 的 overlays 保留 uart7，user_overlays 保留 pdb-uart7，其他项不改。更新设备树需要在核实运动自启动被阻止后受控重启。

```bash
sudo install -m644 pdb-uart7.dtbo /boot/overlay-user/pdb-uart7.dtbo
sudo install -Dm644 pdb_uart.ko /lib/modules/$(uname -r)/extra/pdb_uart.ko
sudo install -m755 select-uart7 /usr/local/sbin/
sudo install -m644 pdb-uart7.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable pdb-uart7.service
# 受控重启后
sudo dmesg | grep 'pdb-uart7 uart-ng7'
sudo grep -E 'r-apbs1|r-uart0|r-twi' /sys/kernel/debug/clk/clk_summary
cat /sys/module/pdb_uart/{refcnt,parameters/rx_dma}
```

板端历史私有备份 ~/pdb-safe/system.tar 可解至空目录检查。只需恢复驱动时用与当前 24 MHz 配套的模块和 overlay。旧模块要与原 overlay、主机和舵机速率一起规划回退，不可盲目覆盖整个 tar。保留原始用户服务禁运动条件。select-uart7 arm 只绑定设备，不发送帧。stock 只用于归还 tty，不能启动串口应用。

## 互锁与恢复

- 默认独占 /dev/pdb-uart7，绑定后 ttyS7 不存在。驱动 open 原子独占，用户态再取 flock。启动前检查 /run/duckbuddy-enable-motion 不存在、原作者 robotd-dev 停用、无另一主机，并核对 /dev/shm/duck-policy.transaction 和 /run/duck-gateway/transaction。前者在 TX 前置一字节，核实 RX 或无应答同步写发送完毕后清零。活动进程持有标记期间不可并行开端口。
- 旧网关故障必须人工确认全链路断电、供电与接线，再建立新会话。仅重启主控或删标记不能证明旧授权已结束。当前直连只有主机能发起事务。普通读的 60 ms 时限远大于 15 个完整应答的实测窗口。零字节超时后，同一打开者等到 TX DMA 回调后至少 70 ms，核对 USR.BUSY、LSR.TEMT、RX FIFO、软件队列和错误计数，再同步停止并重建 RX DMA，用新的序号验证独立设备信息。原失败仍计入诊断，不补发原操作、不把旧样本送入策略。遇到非空坏帧、设备冲突、维护写交接不明或扭矩非零则停查保留现场。
- 实际设备写入点是 [allow.h](../code/orangepi/driver/allow.h) 和 serial_bus::exchange。每次打开默认只允许 10–24 单播 PING/READ、明确 ID 的 SYNC_READ 和合法 PDB 帧。显式 enable_motion 仅对本次独占打开生效，禁用 IAP，只允许追加 WRITE / SYNC_WRITE 到 40 扭矩、42 起六字节目标和 50 起两字节增益。单播核对状态包，广播在 DMA 回调、TEMT 置位及 BUSY 清零后结束，再留 110 µs 间隙。发送完成不能证明执行，须核对反馈。独立 SWD 迁移工具不链接到此路径。

## 驱动与 API

TX 使用单个连续描述符，最大 288 B，DMA 回调归还缓冲区。RX 在打开时先行启动，一字节水位、16 KiB 单描述符 BMODE 环，100 µs hrtimer 取 residue 后按实际进度送 4 KiB kfifo，支持回绕和短包。每笔校验长度与顺序，ioctl 分开返回硬件 OE、线路错误、软件丢弃、DMA 错误及 RX 字节数。关闭时依次取消定时器并同步终止 DMA。厂商控制器保留 extend_desc 引用，其内存随提供者生命周期释放，不循环卸载测试模块。模块参数 rx_dma=0 仅用于同条件 IRQ 对照。

|接口|语义|
|---|---|
|serial_bus|UART、独占、完整事务和诊断。call、snapshot、ping、read、inventory 均为同步访问|
|servo::frame|PING、READ、WRITE、REG_WRITE、ACTION、SYNC_READ、SYNC_WRITE、按组目标组帧与校验。延迟写、ACTION 和缺限流限速的位置写只在模拟器使用|
|hardware|open 完成身份与锁、扭矩核查，sample 组合原生反馈和两路 IMU，finish 复核全部 15 台|
|periodic|start 启动独立绝对时间线程，latest 尝试非阻塞读取，wait 等待更新，submit 只接受下一拍未过期目标，stop 等当前传输完成。每拍消费一次目标，未投递不重放|
|observation|valid、updated、slow_mask、tick、skipped 和时间戳。组接收时间是 Linux 收齐时刻，慢字段独立保留最近更新时间。读失败或缺失时不得继续控制|

工作台的 gateway.status 是兼容 IPC 名称。底层走直连。按 [mapping.toml](../compat/policy/mapping.toml) 顺序 10–14、20–24、15–19，左腿、头颈和右腿，方向和零位见[实测记录](measurements/direct/joints.csv)，组合限制见[行程说明](../compat/walk/README.md#关节标定与组合限位)。位置用每圈 4096 counts，速度按 r16 原换算。电流保留原始计数，HD-1910 目标和反馈按 0.65 mA/计数换算。IMU 以 WXYZ 输入作者 SFLP 适配器，使用 y,x,−z 安装旋转，直连数据只扣除同一帧 SFLP 提供的陀螺零偏，再转到机身坐标。r16 由板载四元数投影重力。运行不需要手动采集 IMU 数据，不加载六面拟合或历史偏移。旧日志按原时钟回放，direct 样本中的 granted 表示 MCU snapshot_us，fast/slow 为 Linux 微秒低 32 位。满 25 次有效姿态后才推理。

## 实测入口

正式构建在 code/orangepi/build 生成 libio.a 和 libpdb.so。内核模块遵循 Kbuild 的输出约定。板端使用 ~/pdb-direct/active 中的维护工具。先停只读 robotd，再执行以下命令核对 15 台的身份、波特率、扭矩、锁和 IMU。

```sh
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl verify --json'
```

需要混合只读测试时才在开发机执行 `make -C code/lab bench CXX=aarch64-linux-gnu-g++`。将 code/lab/build/bench 复制到板端临时目录后，在该目录执行 `taskset -c 6 ./bench 500 50 15 0 15 0 >full.csv`。参数依次为周期数、频率、反馈宽度、慢读台数、分组数上限和 IMU 是否先读。工具与 robotd 互斥。

当前不再常驻记录原始帧。历史审计记录为小端 u64 CLOCK_MONOTONIC 纳秒、单字节类型、u16 长度、载荷。T 是提交前的完整 DMA 字节，R 是确认的完整响应，F 是失败时已收字节，S 是驱动计数，B 是读恢复边界，C 是周期统计。维护记录包含 APP 字节，保存在私有目录。用 code/lab/tests/wire.py 单独核对 TX、帧码、设备顺序和校验和，cycles.py 统计完整周期与升级耗时。
