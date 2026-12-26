# HD-1910 双速维护记录

**已完成迁移，无须再写。** 本次实机为 ID 10–24、副 ID 253、固件 3.46、型号 0x1F0A。早期的 100–86 属于另一时段。当前线束上只读盘点结果优先。

## 操作依据

沿用 37bfc278 里已验证的 USART2 双速、锁定与配置回读思路。[HLS 通用表](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-hls/)说明 6=0 为 1 Mbps、6=1 为 500 kbps，7 是副 ID，55 是 EEPROM 锁。主 ID 和副 ID 都必须排除对其他设备写入的可能。应答等级 1 的本批设备在旧速率下返回改速 ACK。每次只发一笔单播写，等待 TX 完成、回显与完整响应，留 25 ms EEPROM 等待。实测新速率无需重启即生效。未做迁移后的整机断电持久性实验。

```mermaid
sequenceDiagram
    participant L as 开发机
    participant P as G031 SRAM 程序
    participant S as 单台 HD-1910
    L->>P: SWD 邮箱，核对完整请求
    P->>S: 旧速率 0..55 复核
    S-->>P: 身份、40=0、55=1
    P->>S: 55=0
    S-->>P: ACK，单读确认解锁
    P->>S: 6=1
    S-->>P: 本批旧速率 ACK
    P->>S: 500k 读 0..55
    S-->>P: 只允许 6 和临时锁状态变化
    P->>S: 500k 55=1
    S-->>P: ACK，单读核对锁、扭矩和持久字段
    P-->>L: 逐笔记账，再验证其他设备
```

[原始记录](measurements/direct/migration.jsonl.gz)包含下发前落盘、实际完整回显和应答。用以下命令复算 1121 笔事务。第一次全地址盘点和最后一次复查分别覆盖 0–253 中除 200 的全部地址。先试点 ID 10，再逐台 11–24，改速前后检查其余设备。每台 3 笔写，未广播。混速筛查对本批实际请求与应答按不同起始沿、采样相位和 ±4% 偏差枚举 FF FF 候选，结果是离线筛查，不能替代物理隔离或示波器。

```sh
python3 code/lab/tests/migration_report.py docs/measurements/direct/migration.jsonl.gz
```

## 重建与只读救援

在机械固定、确认全链路供电和接线、运动服务停用、无互锁、无其他总线访问者且现有 Flash 已备份后才使用。板端须将 /dev/pdb-uart7 临时设为 000，并确认模块引用为零。维护程序只运行于 SRAM，SWD 调试口本机回环 19666，通信时不 halt。OpenOCD 关闭工作区以免校验代码覆盖 SRAM。

```sh
make -C code/pdb
make -C code/lab rescue
openocd -f code/lab/servo_migration/sram.cfg
# 另一个终端，在空目录记录本批 500 kbps 盘点
python3 code/lab/servo_migration/migrate.py "$BOARD" build/inspection inventory500
```

维护程序只接收邮箱，拒绝所有不在范围的读写。仅对确认仍处于 1 Mbps 的未迁移整组，才依次用同一记录目录的 inventory、pilot、rest、verify。不要在当前机器人上重跑。中断时按日志只读核对，已完成改速的 ID 不重写。无法确定原锁状态、身份、扭矩、回显或写入边界时停止，隔离有疑问的设备。禁止删记录重试、广播改速或发送舵机复位。

结束后先确认邮箱空闲和核对所有结果，关闭 OpenOCD，执行 SWD reset run 回到已知 Flash 程序。核对只有正式 APP 在运行后恢复端口 dialout 组和 0660 权限。旧架构的 1 Mbps 网关不可配合 500 kbps 设备恢复使用。本次无回改需求，双速程序不开放 6=0 写入。
