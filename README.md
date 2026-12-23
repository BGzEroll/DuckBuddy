# DuckBuddy

DuckBuddy 的硬件接口由 Orange Pi Zero 3W（A733）、HAT、STM32G031F8P6 PDB、LSM6DSV16X 和 15 台 HD-1910 组成。ARM Linux 负责发起访问，在独立 I/O 线程中按 100 Hz 交换数据。PDB 接到一次授权后才操作共享单线总线，以完整回复交还总线。IMU 采集和片上姿态融合独立运行，分别约 997 Hz 和 498.5 Hz。

PDB 只提供传感器数据、舵机寄存器访问和时间戳。机械零点、关节映射、轨迹与机器人控制留给上层。正式启动保留原厂 SCP，E902 目前仅支持台架短时接管。

## 工程入口

本分支提供 [r16 完整 robotd 与只读装机工作台](compat/bringup/README.md)、[本轮实机报告](docs/measurements/bringup/README.md)及[独立策略回放](compat/policy/README.md)。最近一次 50 Hz 实机测试发生 UART 接收溢出，PDB 交接未知。人工处理前只用隔离回放，勿执行下方硬件命令。

平台选型与性能边界见 [Orange Pi Zero 3W / A733 能力报告](docs/ORANGEPI_CAPABILITIES.md)，其中区分主线实现、台架实测和仅在实验分支验证的方案。

|目录|内容|详细说明|
|---|---|---|
|[code/pdb/](code/pdb/)|唯一 STM32 裸机固件，C++17、64 MHz、DMA 与 WFI|[引脚、执行流程与烧录](docs/PDB.md) · [IMU 数据与时间](docs/PDB.md#imu-数据与时间)|
|[code/protocol/](code/protocol/)|跨处理器的 Gateway 定义、IMU 类型与主机编解码|[通信协议](docs/GATEWAY.md) · [舵机寄存器](docs/GATEWAY.md#hd-1910-寄存器)|
|[code/orangepi/driver/](code/orangepi/driver/)|BSP 内核模块、设备树覆盖层与 systemd 服务|[安装与设备所有权](docs/ORANGEPI.md)|
|[code/orangepi/io/](code/orangepi/io/) · [tools/](code/orangepi/tools/)|ARM C++ 硬件访问库、周期线程、验证与部署工具|[用户态接口和只读检查](docs/ORANGEPI.md#arm-用户态接口)|
|[code/orangepi/e902/](code/orangepi/e902/) · [firmware/](code/orangepi/e902/firmware/)|ARM 加载接口与共享内存，裸机 RISC-V 程序单独构建|[E902 能力与限制](docs/E902.md)|
|[model/](model/README.md)|HD-1910 机械装配、质量属性与 15 关节动力学|[FreeCAD 整机](model/cad/DuckBuddy.FCStd) · [刚体数据](model/dynamics/links.json) · [MuJoCo 场景](model/mjcf/scene.xml)|
|[docs/measurements/](docs/measurements/)|实机记录和原始数据|[机械尺寸与称重](docs/measurements/mechanical/README.md) · [PDB 验收](docs/measurements/pdb/README.md) · [异步调度](docs/measurements/orangepi/README.md)|

## 快速使用

在仓库根目录运行。首次编译需联网获取 CMSIS 头文件。烧录前停止主机总线访问并接入 CMSIS-DAP。

```sh
make -C code/pdb -j4
make -C code/pdb flash
```

在已安装专用驱动的香橙派上，使用同一提交构建 ARM 程序。以下命令适用于 100 至 86 号舵机全接入的台架，只读取反馈。

```sh
make -C code/orangepi -j2
code/orangepi/tools/build/test-io read:6:2:0:1:20
```

**写目标位置可能使舵机上力。** 操作前阅读[总线授权与事务边界](docs/GATEWAY.md#授权与事务边界)。本板加速度 Z 轴存在已测静态偏移，固件保留原始观测，详见[测量记录](docs/measurements/pdb/README.md)。
