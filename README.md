# DuckBuddy

Orange Pi Zero 3W 经 HAT 和 UART7 独占一根 **500000 bps、8N1 半双工**总线。15 台 HD-1910 2S 用原生飞特协议，PDB 地址 200，只在收到请求后提供 IMU 数据或执行固件维护。原厂 SCP 保持运行。

**本分支仅供有机械支撑的只读台架。** 已实测的关节 ID 是 10–24，全部在 500 kbps。加速度计存在明显静态偏差，机械零位、限位和电流比例未获运动准入。禁止运行作者原版自检、标定、回中、上力及运动服务。即使写当前位置也有上力风险。

- [本轮实测、原始数据和遗留问题](docs/measurements/direct/README.md)
- [PDB 固件与构建](docs/PDB.md) · [协议与寄存器](docs/GATEWAY.md) · [在线升级及 SWD 救援](docs/IAP.md)
- [一次性双速迁移](docs/MIGRATION.md) · [香橙派驱动、时钟、互锁](docs/ORANGEPI.md)
- [r16 只读 robotd 和装机工作台](compat/bringup/README.md) · [模型和 15 关节动力学](model/README.md)

## 常用命令

在仓库根目录执行。将环境变量 `BOARD` 设为目标板 SSH 别名。先确认电源、固定和唯一控制者。维护时只读 robotd 也须停用。遇到交接未知应保留现场，遵循[互锁流程](docs/ORANGEPI.md)，不要重试。

```sh
make -C code/pdb -j4
make -C code/orangepi CXX=aarch64-linux-gnu-g++ -j4
bash code/tests/run.sh
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl info --json'
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl verify --json'
code/maintenance/upgrade.sh "$BOARD"
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl rollback --json'
```

这些命令按需单独使用。普通 make 不烧录。首次安装及 SWD 救援另见 [IAP](docs/IAP.md)。本轮迁移已完成，勿再运行迁移写入。

## 历史数据

[原网关协议](docs/GATEWAY-legacy.md)、[上轮实机故障](docs/measurements/bringup/README.md)、[PDB 历史测量](docs/measurements/pdb/README.md)、[A733 实验报告](docs/ORANGEPI_CAPABILITIES.md)属于此前的时钟、驱动或协议。可在 53b70a8 查看当时的完整代码。当前正式硬件路径只有 code/orangepi/io/direct.cpp，旧网关保留离线夹具。
