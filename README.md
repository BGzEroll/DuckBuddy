# DuckBuddy

DuckBuddy 的硬件底层与机械模型。Orange Pi Zero 3W 是总线唯一主机，直接读取 15 台飞特 HD-1910 2S 和独立 IMU 从机。当前实机接口只允许读取舵机，PDB 可单独在线升级。

```mermaid
flowchart LR
  A["Orange Pi Zero 3W · A733"] <-->|UART7 TX/RX DMA| H["HAT · 500000 bps<br/>8N1 半双工"]
  H <-->|原生飞特协议| S["15 台 HD-1910 2S<br/>ID 10–24"]
  H <-->|自定义帧| P["STM32G031F8P6<br/>PDB 地址 200"]
  P <-->|SPI DMA| I["LSM6DSV16X"]
```

## 快速入口

开发机需要 GNU Make、Arm GNU Toolchain（含 newlib-nano）、AArch64 Linux G++ 和 binutils、Python 3、curl。首次构建下载 CMSIS 头文件。驱动需匹配板端 BSP 的内核头和 dtc，SWD 需 OpenOCD 和 CMSIS-DAP。

```sh
make -C code/pdb -j          # Release APP
make -C code/pdb boot        # 常驻 Bootloader
make -C code/pdb factory -j  # 工厂镜像
make -C code/orangepi -j     # AArch64 静态 IO 库和维护库
```

以下操作按需单独执行。将 BOARD 设为目标 SSH 别名，先确认机器人有独立支撑、运动服务停用、端口空闲、没有未完成事务。新板按 [IAP 指南](docs/IAP.md) 连接 SWD 并首次登记。

```sh
export BOARD=orangepi
make -C code/pdb swd-factory     # 首烧
make -C code/pdb deploy BOARD="$BOARD"  # 日常只更新 APP
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl info --json'
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl verify --json'  # IMU 和 15 台舵机只读核查
```

## 工程与文档

|目录|内容|
|---|---|
|[code/pdb](code/pdb/)|[MCU 和 IMU 数据语义](docs/PDB.md)、[分区、升级与救援](docs/IAP.md)|
|[code/orangepi](code/orangepi/)|[UART7 驱动、部署与 C++ 接口](docs/ORANGEPI.md)、[A733 平台能力](docs/ORANGEPI_CAPABILITIES.md)|
|[code/protocol](code/protocol/)|[共享协议、寄存器与 116 B 快照](docs/PROTOCOL.md)|
|[model](model/README.md)|FreeCAD 装配、质量属性、转动惯量、运动刚体及 MuJoCo 场景，依据[机械测量](docs/measurements/mechanical/README.md)|

默认 50 Hz 读取全部舵机反馈和 IMU，已通过无动作实测。100 Hz 尚未证明稳定。加速度计 Z 轴存在约 +0.6 g 静态偏移。机械零位、方向、限位和真实运动闭环仍需独立验收。

原作者兼容工程和完整实验记录保留在 `feature/pdb-imu-iap-500k` 分支。
