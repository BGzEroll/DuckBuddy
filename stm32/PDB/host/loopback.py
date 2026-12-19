"""独立台架下经 SWD 启动 USART2 TX DMA，真实回显进入网关。不可与外部主机共用。"""
import socket
import subprocess
import time
from bench import request
import gateway

ELF = "build/imu-profile-6400x3-ha1-load0-d32-b0.elf"


class Loopback:
    def __init__(self):
        self.sock = socket.create_connection(("localhost", 6667), timeout=8)
        if self.cmd("set pdb_loopback") != ELF:
            raise RuntimeError("请启动 make loopback")
        symbols = subprocess.check_output(["arm-none-eabi-nm", "-C", ELF], text=True).splitlines()

        def addr(name):
            return int(next(s.split()[0] for s in symbols if s.endswith(name)), 16)
        self.rx = addr("bus::rx")
        self.times = addr("::grant_times")

    def cmd(self, text):
        return request(self.sock, text)

    def memory(self, address, size, n):
        return [int(x, 0) for x in self.cmd(f"read_memory {address} {size} {n}").split()]

    def send(self, packet):
        # RX DMA 监听区只用前 288 B，借后半段作为这次请求的 TX 源。
        src = self.rx + 512
        payload = " ".join(map(str, packet))
        self.cmd(f"write_memory {src} 8 {{{payload}}}")
        self.cmd(f"mww 0x40020044 0; mww 0x40020050 {src}; mww 0x40020048 {len(packet)}; "
                 "mww 0x40020004 0xf000; mww 0x40020044 0x91")

    def run(self, packet, op, seq):
        previous = self.memory(self.times + 8, 32, 1)[0]
        self.send(packet)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            grant, start, done = self.memory(self.times, 32, 3)
            if done != previous:
                break
            time.sleep(.005)
        else:
            raise TimeoutError("未收到 TC")
        head = self.memory(self.rx, 8, 4)
        size = head[2] + 128 * head[3]
        if not 26 <= size <= 1418:
            raise ValueError(head)
        body = bytes(self.memory(self.rx, 8, size))
        result = gateway.decode(body, op, seq)
        result.update(request=len(packet), response=size, dispatch_us=((start-grant) & 0xffffffff)/64,
                      reply_us=((done-start) & 0xffffffff)/64)
        return result


if __name__ == "__main__":
    link = Loopback()
    print(link.run(gateway.frame(gateway.IMU, 1), gateway.IMU, 1))
    print(link.run(gateway.exchange(2, range(100, 85, -1)), gateway.EXCHANGE, 2))
