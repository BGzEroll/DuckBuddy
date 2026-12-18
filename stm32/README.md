# DuckBuddy PDB IMU

独立的 STM32G031F8P6 裸机固件。PA4 为片选，PA5/6/7 为 SPI1 SCK/MISO/MOSI，保留 SWD，未使用 IMU 中断引脚、舵机总线或上位机控制链路。

## 构建与调试

需要 GNU Make、Arm GNU Toolchain（含 newlib-nano）、curl、OpenOCD 和 Python 3。第一次构建下载固定版本的 CMSIS Core 和 G0 设备头文件到 build/include。连接 CMSIS-DAP 后在本目录执行

```sh
make -j
make flash
make rtt
```

在第二个终端执行 `python3 monitor.py`，每秒显示各自最新的两类观测及统计。加 `--all` 输出收到的每条观测。按 Ctrl+C 结束，重新烧录前先停止 OpenOCD。局域网监视页用 `python3 -B dashboard.py`，浏览器访问开发机的 HTTP 18087 端口。页面只读，显示最近收到的两种观测及统计。OpenOCD 的 RTT 服务只监听本机 9090 端口。

`make rtt` 持续检查本机 RTT 数据流。连续 2 秒没有字节时先在原 SWD 会话重启 RTT 读取，再等 2 秒仍无数据或 OpenOCD 退出时自动重新连接探针。网页和命令行会自动重连，等待排针恢复接触即可。重新烧录前要停止整个 `make rtt` 任务，单独结束 OpenOCD 会触发重连。重连期间可能丢失调试样本，供电中断或探针重新连接后 IMU 时间戳可能从头开始。

默认 `make flash` 使用 4 kHz、4 字、RTT 每 16 帧发 1 帧。用 `make flash RATE=2000 WORDS=8` 或 `make flash RATE=4000 WORDS=8` 复测初始方案。构建输出中 Flash 为 text + data，静态 SRAM 为 data + bss。

## 数据路径

- HSI16 经 PLL 倍频至 64 MHz。TIM2 以 64 MHz 自由运行，CC1 按固定周期递增。比较中断拉低 CS，启动 DMA1 通道 1/2，DMAMUX 请求来自 SPI1 RX/TX。接收完成中断释放 CS 并处理本次数据。两个中断同优先级，主线程 WFI。
- SPI1 Mode 3，8 MHz。每次发 0xF8 和 28 个空字节，利用 0x7E → 0x78 回绕读 4 个完整字。连续 FIFO，六轴高性能模式 960 Hz，±8 g、±1000 °/s，SFLP 480 Hz。每时隙写时间戳，关闭压缩和温度批处理。
- 时间以 IMU tick 为基准。按 [ST AN5763 §6.4、§9.11](https://www.st.com/resource/en/application_note/DM00851721.pdf) 用有符号 INTERNAL_FREQ_FINE 计算每 tick 的微秒数 `1e6 / (46080 × (1 + 0.0013 × fine))`。无符号 32 位差分累加至 64 位，低 32 位即原生读数。计数从 IMU 启动开始，未同步主机时钟。
- 两个 publish 回调分别提供六轴和 SFLP 数据，使用传感器坐标，保留重力与陀螺零偏。四元数按 [ST 示例 sflp2q](https://github.com/STMicroelectronics/STMems_Standard_C_drivers/blob/master/lsm6dsv16x_STdC/examples/lsm6dsv16x_sensor_fusion.c) 从半精度 xyz 恢复，向量长度超出 1 时归一化，并选取与前一帧点积非负的符号。输出顺序 wxyz。

## 时隙和调试输出

实机抓到的一个时隙依次出现时间戳、陀螺、加速度，以及按半速出现的零偏、重力和四元数。三组 SFLP 字比六轴晚到，可能分布在几次 DMA 中。TAG_SENSOR 为 0 时载荷可能重复上一次的内容，跳过该字后仍需继续解析。遇新时间戳或 TAG_CNT 变化即清空前一时隙的待配对字段。六轴、SFLP 各自收到完整的新数据后立即发布。IMU tick 标记的是 FIFO 时隙，未补偿传感器内部群延迟。

RTT 上行通道 0 使用 2048 字节非阻塞环形缓冲，空间不足整包丢弃。数据包小端序，头为 `DA 6B 类型 FINE`，FINE 为有符号字节。

|类型|载荷|总字节|
|---|---|---:|
|1|uint64 tick、加速度和角速度各 3 个 int16|24|
|2|uint64 tick、wxyz 共 4 个 float32、重力和零偏各 3 个 int16|40|
|3|每秒一次，字段依照 stream.h 的 Stats，19 个 uint32|80|

三轴转换采用 [ST 数据手册](https://www.st.com/resource/en/datasheet/lsm6dsv16x.pdf) 和 [ST 驱动](https://github.com/STMicroelectronics/lsm6dsv16x-pid) 给出的系数。加速度和重力为 0.244、0.061 mg/LSB，角速度和零偏为 35、4.375 mdps/LSB。固件回调和监视工具均转换到 SI 单位。

`RTT_DIV` 只影响调试输出。当前 USB/IP 链路测试每 8 帧发 1 帧仍有 RTT 丢包，默认每 16 帧发 1 帧，约 60/30 Hz。可用 `make flash RTT_DIV=1` 尝试全量输出，需足够的探针吞吐。未连接读端时缓冲会满，重连后先消耗积压数据。网页显示的频率来自固件全量计数。

## 实机结果

[逐秒计数](bench.csv) 包括三档对照和最终验证。下面的对照排除连接初始的第一份统计，原记录保留了连接时的 RTT 丢包。

|调度和字数|窗口|中断体占用|DMA 均值|六轴平均时差|SFLP 平均时差|
|---|---:|---:|---:|---:|---:|
|2 kHz × 8|8 s|9.19%|58.91 µs|336 µs|1040 µs|
|4 kHz × 8|8 s|10.74%|58.91 µs|200 µs|898 µs|
|4 kHz × 4|17 s|9.76%|30.91 µs|196 µs|900 µs|

- DMA 指 TIM2 中断开始到 FIFO RX 完成中断入口。中断体占用为 TIM2 测得的各处理函数主体周期之和除以 64 MHz，未含异常入栈、出栈等开销。主循环休眠。
- 六轴每 13 帧、SFLP 每 11 帧在发布所在批次处理完毕后抽测一次，冲突时优先 SFLP。额外 5 字节 SPI DMA 读取实时 TIMESTAMP0…3，与所属 FIFO 时间戳相减。时差含探测开销，分辨率为 1 tick，未含 RTT 和网络延迟。实读 FINE = −3，每 tick 约 21.7864 µs。
- 最终重新烧录并校验后，网页与命令行同时读取，连续 25 个 MCU 秒共 100000 次 FIFO DMA、23878 组六轴、11939 组 SFLP。时间间隔异常、残缺、采集错误、RTT 丢包均为零。六轴和 SFLP 平均时差为 196.5、898.3 µs，观测峰值为 326.8、1024.0 µs。中断体占用 9.70%，完成处理最大 96.41 µs。Flash 8992 B，静态 SRAM 2460 B，未测栈峰值。
- 64 位回绕使用构造序列检查，未运行到芯片自然回绕。网页所示姿态未做外部精度验证。现场观察到加速度模长约 13.7 m/s²。绕开 FIFO、切换四档量程直接读输出寄存器，均约 13.6–13.7 m/s²。该现象保留待查，未做软件补偿或人工标定。
