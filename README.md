# DuckBuddy

> [!CAUTION]
> **严重事故 · 对 Codex 严重警告、记过批评。** 反复前扑撞地和高位直接卸颈造成的头部撞击都是 SD 卡座脱落的事故因素。用户为此深夜焊修。
>
> **严重警告，禁止钻牛角尖。** 不得为凑次数反复起落，也不得把低位稳定曲解成必须证明零间隙，反复要求用户确认。操作前必读[事故通报与停试要求](docs/起坐实机严重事故.md)。首次异常立即停止该批试验，禁止撞击重试。调试产物只放内存，经 SSH 回传，禁止写入 SD 卡。

Orange Pi Zero 3W 经 HAT 和 UART7 独占一根 **500000 bps、8N1 半双工**总线。15 台 HD-1910 2S 用原生飞特协议，PDB 地址 200，只在收到请求后提供 IMU 数据或执行固件维护。原厂 SCP 保持运行。

**本实验分支默认卸力，实机控制需独立启用。** 已实测的关节 ID 是 10–24，全部在 500 kbps。关节已卸力标定，电流按 r16 的 0.65 mA/计数换算。加速度计存在明显静态偏差。实验分支的 RAM 调试、起坐与停止须按[交接说明](compat/walk/AUTONOMOUS.md)执行。禁止运行作者原版自检、标定、回中、上力及运动服务。即使写当前位置也有上力风险。

- [手动标定、r16 控制与停止](compat/walk/README.md)
- [底层实测、原始数据和遗留问题](docs/measurements/direct/README.md)
- [PDB 固件与构建](docs/PDB.md) · [协议与寄存器](docs/PROTOCOL.md) · [在线升级及 SWD 救援](docs/IAP.md)
- [一次性双速迁移](docs/MIGRATION.md) · [香橙派驱动、时钟、互锁](docs/ORANGEPI.md)
- [r16 只读 robotd 和装机工作台](compat/bringup/README.md) · [模型和 15 关节动力学](model/README.md)

## 常用命令

在仓库根目录执行。将环境变量 `BOARD` 设为目标板 SSH 别名。先确认电源、固定和唯一控制者。维护时只读 robotd 也须停用。遇到交接未知应保留现场，遵循[互锁流程](docs/ORANGEPI.md)，不要重试。

```sh
make -C code/pdb -j4             # 正式 APP
make -C code/pdb boot            # 单独构建 Boot
make -C code/pdb factory -j4     # 完整镜像和 ELF
make -C code/orangepi CXX=aarch64-linux-gnu-g++ -j4
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl info --json'
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl verify --json'
make -C code/pdb deploy BOARD="$BOARD"
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl rollback --json'
```

这些命令按需单独使用。普通 make 不烧录。SWD 首烧用 `make -C code/pdb swd-factory`，救援用 `make -C code/pdb swd-rescue`，操作条件见 [IAP](docs/IAP.md)。本轮迁移已完成，勿再运行迁移写入。

## 历史数据

[原网关协议](docs/GATEWAY.md)、[上轮实机故障](docs/measurements/bringup/README.md)、[PDB 历史测量](docs/measurements/pdb/README.md)、[A733 实验报告](docs/ORANGEPI_CAPABILITIES.md)属于此前的时钟、驱动或协议。可在 53b70a8 查看当时的完整代码。当前正式通信栈在 code/orangepi/io，历史 PTY 测试从 Git 提取旧代码。

## 架构

```mermaid
flowchart TD
    IPC["工作台、订阅者"] <-->|只读 IPC| R["r16 robotd 50 Hz"]
    R --> S["Shadow · 原作者 ONNX / FakeIo"]
    R <-->|观测| P["C++ hardware"]
    R -->|显式控制会话| W["实测限位、增益与同步目标"]
    W --> P
    P --> D["UART7 独占驱动 · TX DMA + BMODE RX DMA"]
    D <-->|PL2 / PL3| B["HAT · 500 kbps 半双工总线"]
    B <-->|原生飞特| F["HD-1910 × 15"]
    B <-->|D5 51 / D5 52| U["PDB 200 · APP 或 Boot"]
    U <-->|仅 APP 用 SPI DMA| I["LSM6DSV16X"]
    C["pdbctl · 与 robotd 互斥"] --> D
```

|目录|用途|
|---|---|
|code/pdb/app、boot、common、linker|采集与快照、引导程序、启动、硬件复用和链接布局|
|code/protocol|分区、共线编解码、IMU 字段与线格式|
|code/orangepi/driver、io、tools|BSP 模块、C++ 访问和调度、板端 pdbctl|
|code/pdb/tools|开发机镜像校验、打包、差异页烧录、SSH 部署|
|code/lab|独立模拟、台架测试、历史双速迁移和审计|
|compat/policy、compat/bringup|r16 适配、回放、工作台与 Shadow|
