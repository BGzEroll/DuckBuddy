"""Orange Pi Zero 3W + DuckBuddy HAT 单主机。用户态只使用 ttyS7，无需访问物理内存。"""
import fcntl
import os
import select
import termios
import time
from contextlib import contextmanager

import gateway as g


@contextmanager
def open_uart(port="/dev/ttyS7"):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        attr = termios.tcgetattr(fd)
        attr[:6] = [0, 0, termios.CS8 | termios.CLOCAL | termios.CREAD, 0,
                    termios.B1000000, termios.B1000000]
        attr[6][termios.VMIN] = 1
        attr[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSAFLUSH, attr)
        yield fd
    finally:
        os.close(fd)


def transact(fd, packet, op, seq, timeout=.060):
    """一笔授权。完成帧通过校验才返回，附带本次总线上旁听到的原始流。"""
    # 当前 HAT 刚开始驱动总线时首字节会移一位。实测 AA 在 PDB RX 端为 D5。
    request = b"\xaa" + packet[1:]
    deadline = time.monotonic() + timeout
    if os.write(fd, request) != len(request):
        raise IOError("授权发送不完整")
    data = bytearray()
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([fd], [], [], remaining)[0]:
            raise TimeoutError(f"未收到完整授权回复，序号 {seq}，已收 {len(data)} 字节")
        data.extend(os.read(fd, 4096))
        # 原始寄存器中也允许出现 D5 52。只有长度、地址、序号及 CRC 都通过才完成。
        start = 0
        while (pos := data.find(b"\xd5R", start)) >= 0:
            if pos + 4 > len(data):
                break
            start = pos + 1
            size = data[pos+2] + 128 * data[pos+3]
            if not 26 <= size <= 1418 or pos + size != len(data):
                continue
            try:
                result = g.decode(data[pos:pos+size], op, seq)
            except ValueError:
                continue
            # 完成帧证明本次请求已发完，此时复位 tty 发送环的读写下标。
            termios.tcflush(fd, termios.TCOFLUSH)
            return result, bytes(data[:pos])


def exchange(fd, seq, ids, targets=(), register=42, imu=True, shared=True):
    """targets 与 gateway.exchange 相同。共享模式严格匹配本次读请求和全部状态包。"""
    packet = g.exchange(seq, ids, targets, register, imu, shared)
    result, raw = transact(fd, packet, g.EXCHANGE, seq)
    if result["status"]:
        raise ValueError(f"网关错误 {result['status']}，设备错误 {result['device_error']}")
    if [rec[0] for rec in result["feedback"]] != list(ids):
        raise ValueError("设备列表不符")
    if shared and ids:
        result["feedback"] = g.shared_records(result, raw[-21*len(ids):])
    return result
