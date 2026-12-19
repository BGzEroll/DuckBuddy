# DuckBuddy r16 Gateway 实验版

**未经实机验证。仅用于 Orange Pi Zero 3W、STM32G031F8P6 自研 PDB、15 台 HD-1910 和 2S。** 请先备份原卡。原版 500 kbps 舵机、原版 PDB 固件和本版不能混用。未装齐机械零件时不要启用运动。

## 安装

1. 在发行目录执行 `sha256sum -c SHA256SUMS`。所有产物共用 `BUILD.txt` 的版本记录。使用合适的 SWD 调试器，断开舵机电源，停止任何总线程序。确认接线与供电后，给 PDB 的 STM32G031F8P6 烧录同包 `pdb.elf`。使用裸文件 `pdb.bin` 时起址是 **0x08000000**。以下命令任选其一，烧录后核对 verify 结果。

   ```sh
   openocd -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg -c "adapter speed 4000; program pdb.elf verify reset exit"
   openocd -f interface/cmsis-dap.cfg -f target/stm32g0x.cfg -c "adapter speed 4000; program pdb.bin verify reset exit 0x08000000"
   ```

2. 在 Linux 主机解压 TF 卡镜像，先校验原始 img。**刷卡前设置登录信息**，用自己的 SSH 公钥方便装机工作台连接。脚本使用 loop 挂载本地 img，交互设置 orangepi 密码。不要上传个性化后的副本。原始发行镜像没有可用的预设系统登录密码，SSH 主机密钥在首次开机生成。

   ```sh
   name=DuckBuddy-r16-gateway-experimental
   7z x "$name.img.7z"
   sha256sum -c "$name.img.sha256"
   sudo bash provision.sh "$name.img" ~/.ssh/id_ed25519.pub
   ```

3. 将设置好的完整 img 写入至少 16 GB 的 TF 卡。首次启动保持舵机断电，等待系统扩容、生成语音库和 SSH 主机密钥。沿用 r16 的 DuckBuddy-Setup 配网，限可信局域网使用。确认设备 IP 和 SSH 指纹。网页控制台为 `http://设备IP:8088`。原版默认不开 robotd 和手柄服务。

## 已有原版 r16 系统升级与还原

仅适用于 r16 console 官方 HD-1910 原版、内核 `6.6.98-sun60iw2`，需要原有 ONNX 文件、默认软链接及运行时。托稳机器人，先卸力并切断舵机电源。以 orangepi 运行 `duck-services off -y`，关闭装机代理和其他总线进程。用独立 USB 调试板逐只将旧舵机恢复到 1 Mbps，核对寄存器 6 为 0。不得在 PDB 总线上切换速率。

```sh
tar xzf DuckBuddy-r16-gateway-experimental-upgrade.tar.gz
sudo python3 upgrade/install.py install
sudo reboot
```

安装保留 `~/robot/duck.toml` 的关节、方向、零位、电流系数和策略配置。原文件、驱动及启动配置的备份在 `/var/backups/duck-gateway-r16/`。不要覆盖安装原作者升级包，不要在未重建驱动的情况下更换内核。还原前再次停服务、断舵机电，运行 `sudo python3 upgrade/install.py restore`，然后关机。还原只恢复本包替换的文件。请自行按原系统恢复 PDB、舵机波特率及 EEPROM 标定，确认一致再开服务。还原不回滚舵机里的 ID 和零位，升级后修改过偏移时尤其要复核。

## 初次测试顺序

1. 首先确认 `uname -r`、`systemctl status pdb-uart7`、`ls -l /dev/pdb-uart7` 和 `id`。设备应为 root:dialout、0660，用户在 dialout 组，ttyS7 不再绑定。禁止用 E902 或通用串口程序抢占。只给 PDB 逻辑供电，使用 `duck-gateway test_imu` 检查双序号、时间戳、四元数、三轴和投影重力。整机直立时 projected 约为 [0,0,-1]。分别倾斜验证轴向和符号。保留原安装映射 y,x,-z 和 trim，未补偿历史 Z 轴偏移。
2. 在电脑解压 `*-bringup.tar.gz`，安装 Python 3.11+、OpenSSH、numpy、mujoco、Pillow、pyserial。用已配公钥的账号连接。Linux 无桌面环境可用 Mesa OSMesa 和 `MUJOCO_GL=osmesa`。在 bringup 目录运行下列命令，打开 `http://localhost:8780`。零位页另用 8781。烧录页如需使用请安装 probe-rs，工具使用随包 ELF。

   ```sh
   python3 tools/bringup/app.py --host orangepi@设备IP
   ```

3. 准备独立断电手段。一次只新接一台未装舵盘、空载的舵机，断电插拔。向导选机器人总线，扫描、核对型号 0x1F0A 和 ID，按 15→1 编号或使用自己的映射。200 为 PDB 保留地址。确认模式 0、限位 0..4095 和锁状态。工具中的 500k 只用于隔离的 USB 旧舵机。先用 `duck-gateway scan '{"lo":1,"hi":15}'`、`duck-gateway ping 10` 只读检查。
4. **写目标 42 即可能上力**。先在限流电源下以低限流、低限速验证单舵机保持和卸力，核对实际电流。原镜像采用 0.65 mA/count，另一份资料为 6.5，尚未独立验证。按测量设置 `[bus].current_ma_per_count`，限流和反馈一起换算。1300 mA 是原版配置值，不能据此保证实际电流。单台正常后再接全链，运行 `duck-gateway test_bus` 核对回包和状态。
5. 托稳整机、腿部悬空，逐轴验证映射和方向。工作台按原顺序标零，写 31 前确认卸力，保存配置备份及原偏移，读回锁、偏移、位置并断电复核。多圈读数需断舵机电后复查，未模拟硬件清圈成功。测试 `duck-gateway relax_all`，独占总线时核对配置中每台 40。robotd 在运行时仅通过 IPC 请求卸力，请确认实际状态。**停进程不保证卸力**。
6. 标定后执行 `duck-services on`。检查 `systemctl --user status robotd-dev padd-dev`、`~/robot/recs/robotd-service.log` 和网页模型状态。在支架上先验证回 home、卸力、头嘴和手柄，再评估站立与小步。拾取、起立、翻滚和跌倒恢复留到机械完整、实测方向和电流均正确后，在有保护的场地逐项测试。

若提示 Gateway 交接未知，立刻切断舵机电源。检查 PDB、电源、线束和驱动后整机断电重启。不要删 `/run/duck-gateway/transaction`、重放目标或绕过互锁。网关无法在失去发送权后保证卸力。

## 来源、边界与复现

基于 [Animan-AI/DuckBuddy 的 opi-image-r16](https://github.com/Animan-AI/DuckBuddy/releases/tag/opi-image-r16)，源码固定到 `4f95c077e11874ee2eae00cbe75e12a69ad4b0d1`。保留上游 LICENSE、NOTICE 与 UPSTREAM-CHANGES.md。上游标签的参数名和发布二进制不同，本版让参数解析器及注册表识别发布配置的 `hd1910_servo_profile` 和 `hd1910_local_goal`。未移植 3S 专用扩展。模型、控制器、动作顺序及 61 输入、14 输出、50 Hz 沿用 HD-1910 r16。五个模型分别为 9497、13995、8997、8497、11497。

本版新增 Gateway RobotIo，读用完整 EXCHANGE，写用独立 SYNC_WRITE 保持原版先读后算再写。通过项目 C++ Hardware 和 Uart 处理协议。初始化核对寄存器，卸力、回读，再写 48、44、46、50、51。运动写 42 起 6 字节，速度反馈沿用上游一拍延迟。传感器采用 PDB 的 wxyz、rad/s 和发布序号。先从传感器到世界四元数右乘安装逆旋转，再逆旋转世界负 Z，原版可选三点中值保留。PDB 比力参考和加速度单独提供给诊断，不改变策略输入。异常时不使用上一帧代替新反馈。

工作台使用板端 Gateway 代理。原版 setup_ids 和 set_baud 的工作流由配置向导和隔离 USB 转回 1 Mbps 取代。ping_all、bam_record 和 latency_test 的适配版在 `/usr/local/lib/duck-gateway/`，后两项仅限独立摆杆台，禁止在装配机器人上运行。未验证实际引导、模块加载、串口电气兼容、持续 50 Hz、EEPROM 行为、电流系数、IMU 偏移、动作效果、手柄、相机、音频、联网及 AI 服务。

在项目 test/r16-compat 分支，Debian 13 x86-64 的空工作目录至少留 20 GiB，安装 Rust 和 aarch64-unknown-linux-gnu 目标、arm-none-eabi 工具链与 newlib、g++-aarch64-linux-gnu、build-essential、libssl-dev、pkg-config、patch、curl、7zip、device-tree-compiler、kmod、qemu-user、systemd、e2fsprogs、zerofree、shellcheck、Node、Python venv 和 libosmesa6。激活装有 numpy、mujoco、pillow、pyserial、ruff 的虚拟环境，从仓库根运行 `compat/r16/build.sh /绝对路径/空目录`。挂载和离线检查需要 sudo。过程从固定上游源码应用 r16.patch，使用 Cargo.lock，校验上游压缩包、镜像及升级包，使用镜像内核头包。产物在工作目录 dist 下。版本记录见 BUILD.txt，文件系统时间和归档元数据会随重建变化。
