# r16 直连实验

## 卸力标定

先在开发机按 [bringup](../bringup/README.md) 准备 r16 和 MuJoCo 环境。先停所有总线访问程序并确认支撑、卸力、事务和电池，再从仓库根目录运行。BOARD 是香橙派 SSH 别名。浏览器在同一可信局域网访问开发机的 8782 端口。默认只监听本机。

```sh
make -C code/orangepi -j4
mkdir -p build/walk
aarch64-linux-gnu-g++ -std=c++17 -O2 -Icode/orangepi/io compat/walk/capture.cpp code/orangepi/build/libio.a -o build/walk/capture
ssh "$BOARD" 'mkdir -p ~/r16-walk'
scp build/walk/capture "$BOARD:r16-walk/"
MUJOCO_GL=osmesa python3 compat/walk/calibrate.py --render
python3 compat/walk/calibrate.py --listen "$LAN_IP" ssh "$BOARD" ./r16-walk/capture
```

每轴依次记录机械零位、图示正向和反向的安全行程。嘴单独合拢和张开。不要硬顶。左右按机器人自身方向，参考图来自作者 joint_align。按下记录才采集，关节各取 6 帧，姿态每次 5 秒。结果在 build/walk/manual.json 和 imu-*.json，跨圈必须复核。记录不自动生效，不会写入 EEPROM。Ctrl+C 结束后检查 capture exit 0，再切换到其他工具。
