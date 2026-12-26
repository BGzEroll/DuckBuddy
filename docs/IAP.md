# 单 APP 升级与救援

## 边界

[layout.h](../code/protocol/layout.h) 同时供链接、程序和打包器读取。Boot 只通过 SWD 安装，IAP 没有任意地址写、Boot 自升级、Option Bytes 或系统区入口。

|区域|起始|容量|用途|
|---|---|---|---|
|页 0–1|08000000|4 KiB|HSI16、USART2 BRR=32、停等轮询|
|页 2–30|08001000|58 KiB|单一 APP，包括向量表、偏移 192 的 G031 标记、目标地址与测试标识|
|页 31|0800F800|2 KiB|开头 24 B 为 AppInfo，其余 FF|
|SRAM|20000000–20001FEF|8176 B|数据和栈，初始 MSP 可等于 20001FF0|
|保留邮箱|20001FF0–20001FFF|16 B|两边都不清零，维护标记、反码、复位原因|

AppInfo 依次为 u32 标记 31333047h、实际长度、镜像 CRC32、前 12 B 的 CRC32、u64 提交字 54494D4D4F434244h。CRC32/ISO-HDLC 使用反射多项式 EDB88320h、初值和末异或 FFFFFFFFh，123456789 得 CBF43926h。CRC16 同一输入得 29B1h。CRC 用于检错，不能验证发布者身份。

冷启动校验提交字、信息 CRC、尺寸、标记、MSP 八字节对齐、Thumb 入口在有效 APP 内及全镜像 CRC。通过硬件 CRC 校验后，HSI16 下保留约 120 ms 的维护窗口，收到 71h 可停留。未截获时复位 TIM2 和 USART2、关闭相关时钟、释放 DE，再设置 VTOR、MSP 并跳转。ENTER 通过邮箱 21415049h 和反码加软件复位进入维护，标记只消费一次。APP 无效、ECC 双错读导致校验失败或独立看门狗复位均留在 Boot。RUN 只对校验成功的镜像复位启动。正常启动不写 Flash。坏 APP 若仍喂狗且不响应，现场没有 NRST 远控保证，须用 SWD。

## 日常操作

先确认无动作进程、支撑和线路安全、没有未知事务，参见[互锁](ORANGEPI.md)。板端已完成首次登记时，在开发机执行下面任一条。变量 BOARD 为目标 SSH 别名。

```sh
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl info --json'
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl health --json'
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl imu --json'
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl config --json'
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl verify --json'
make -C code/pdb deploy BOARD="$BOARD"
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl rollback --json'
ssh "$BOARD" 'cd ~/pdb-direct/active && ./pdbctl recover --json'
```

板端需要单独留在维护模式时执行 `./pdbctl bootloader`，只有镜像仍有效才用 `./pdbctl run` 重新启动。

一键脚本交叉构建、校验并通过 SSH 部署 APP 和工具。仅传 pdb.bin，使用独立目录，只有成功后才原子切换 active 链接。工具目录不再留 APP 副本，失败时清理本次传输目录，成功后回收上个工具目录里经过清单校验的文件。指定其他已构建的 APP 可在板端执行 `./pdbctl flash /path/to/pdb.bin --json`。备份以 SHA-256 为文件名，位于用户私有 ~/.local/state/pdb，state.json 保存 current、previous、staging 和阶段，临时文件 fsync 后 rename 并同步目录。同一镜像已运行时只复验。首次用 `./pdbctl adopt pdb.bin --json` 登记通过实机健康验收的工厂 APP。verify 比对板型、尺寸、启动时验证过的 CRC 和标识，检查健康、采样推进、四元数、频率与 15 个寄存器组。它不从 MCU 上传全量镜像，逐字节验证另用 SWD。

开发机使用 [image.py](../code/pdb/tools/image.py)、[factory.py](../code/pdb/tools/factory.py) 和 [upgrade.sh](../code/pdb/tools/upgrade.sh)。日常 deploy 只增量构建 APP 和板端维护库。首次全新板在通过 SWD 安装后，按下列方式临时放置 [pdbctl](../code/orangepi/tools/pdbctl) 和同一份镜像检查脚本，完成首次登记。已有 current 的板无需重复。

```bash
make -C code/orangepi CXX=aarch64-linux-gnu-g++ build/libpdb.so
tar -cf - -C code orangepi/tools/pdbctl orangepi/build/libpdb.so pdb/tools/image.py protocol/layout.h pdb/build/pdb.bin |
  ssh "$BOARD" 'set -eu; d=$(mktemp -d); cd "$d"; tar xf - --transform="s,.*/,,g"; ./pdbctl adopt pdb.bin --json; rm -f pdbctl libpdb.so image.py layout.h pdb.bin; cd ..; rm -rf "$d"'
make -C code/pdb deploy BOARD="$BOARD"
```

## 停等事务与失败

1. 独占打开，核实全部扭矩 0、锁 1、波特率码 1、身份和寄存器。主机拒绝错误分区和向量，核对本地归档哈希。01h 在 APP 与 Boot 均可识别模式，Boot 另使用 71h 开始会话。APP 先应答 ENTER，再复位。Boot 仅受理紧跟 INFO 的下一序号 BEGIN，孤立 WRITE 不擦除。
2. BEGIN 先擦信息页并检查空白，才擦覆盖到的 APP 页。WRITE 用 256 B 对齐相对偏移，尾块补 FF，按 8 B 双字编程，检查状态并读回。仅接收顺序块。已完成块完全一致才重复 ACK，不重新编程。FINISH 按实际长度从 Flash 复算，写前 16 B 后再写最终提交双字，重新校验、应答、复位。
3. Boot 逐字节等本机回显，末字节另等 USART TC，每次上限 1600 个 HSI16 周期（100 µs）。UART 错误、错回显或等待超时均立即释放发送器，写入一次性维护邮箱并软件复位。即使 FINISH 已提交，失败也保持维护状态。该机制不依赖 IWDG，也不自动重发事务。
4. 进程在确认 ACK 后退出时，重新用 INFO 确认模式和 done。done 按补齐长度计，不做断点续传。Boot 中 recover 从头写 current，rollback 从头写 previous。若接收到合法 NAK 或新 APP 不健康且安全会话仍成立，工具只尝试一次已验证 current，原命令仍报失败。扭矩异常、盘点失败、未收到可验证完成帧或交接未知时禁止自动恢复，保留标记。无法证明交接时不能用 INFO 试探丢 ACK，先按互锁流程建立新会话。验证失败后芯片上不保证仍有旧 APP。
5. 原网关从 08000000 启动，不能作为 IAP 包。还原旧系统涉及舵机逐台回迁、旧 PDB 和主机时钟三者，须再核实安全状态，不能单独换回旧网关。当前双速工具只开放本次迁移方向。

## SWD 工厂首烧或救援

机器人独立支撑。先停总线访问，确认已有可验证的安全会话、15 台卸力、同一板备份、目标型号和供电。R2f J2 顺序为 1 SWDIO、2 SWCLK、3 GND、4 3V3。整机自供电，4 脚悬空，禁止探针并联供电。先低速核对 40015800h 低十二位 466h、1FFF75E0h 半字 64 和板上器件。禁止改保护位。运行前另存两次一致的完整转储在开发机和板端私有目录，避免用反复覆盖的 build/readback.bin 作唯一备份。

```sh
make -C code/pdb factory -j4
make -C code/pdb swd-factory   # 首次
make -C code/pdb swd-rescue    # 救援时选这一条
```

两个显式 SWD 入口使用相同工厂包，比较当前读回与目标，先使信息页失效，擦写有差异的页，最后写信息页，整片验证后复位。只有 SWD 才涉及 Boot 页。禁止在 Flash 忙时断电。原有私有备份在开发机 build/direct/legacy-1.bin、legacy-2.bin 和板端 ~/pdb-safe/legacy.bin。恢复当前架构优先使用验收过的 factory.bin。
