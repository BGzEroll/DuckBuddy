"""PTY peer, only for offline regression. Never connects to a physical port."""
import binascii
import ctypes
import os
import pathlib
import pty
import select
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tty
from unittest.mock import patch

import agent
import gateway_bus as gw

work = pathlib.Path(sys.argv[1])
mark = work / 'transaction'
port = work / 'device'
master, slave = pty.openpty()
tty.setraw(slave)
port.unlink(missing_ok=True)
port.symlink_to(os.ttyname(slave))
mark.write_bytes(b'')
assert ctypes.sizeof(gw.Motion) == 96 and ctypes.sizeof(gw.Motor) == 16


def crc(data):
    return binascii.crc_hqx(data, 65535)


def decode(packet):
    assert packet[:3] == b'\x00\xd5Q'
    data = bytearray()
    k = 5
    while k < len(packet):
        n = 255 - packet[k]
        assert n and k + n <= len(packet)
        data.extend(packet[k+1:k+n])
        k += n
        if n < 255 and k < len(packet):
            data.append(255)
    assert crc(data) == 0 and data[0] == 200
    return data[:-2]


def encode(data):
    data += struct.pack('>H', crc(data))
    out = bytearray(b'\xd5R\0\0')
    for chunk in data.split(b'\xff'):
        while len(chunk) >= 254:
            out.extend(b'\0' + chunk[:254])
            chunk = chunk[254:]
        out.append(254 - len(chunk))
        out.extend(chunk)
    out[2:4] = bytes([len(out) % 128, len(out) // 128])
    return out


def initial(i):
    a = bytearray(71)
    a[3:7] = bytes([10, 31, i, 0])
    a[11:13] = b'\xff\x0f'
    a[55] = 1
    a[56:60] = struct.pack('<HH', 2048, 32769)
    a[62:64] = bytes([74, 32])
    a[69:71] = struct.pack('<H', 32778)
    return a


ids = list(range(1, 16))
regs = {i: initial(i) for i in ids}
calls, writes = [], []
mode = ''
cycle = seq = 0


def motion():
    global seq
    seq += 1
    s = seq - (cycle == 26)
    return struct.pack('<fQIf6fIQIf10fI', 20., s*100, 1000, .001, 0, 0, -9.8, 0, 0, 0, s*2,
                       s*100, 1000, .002, 0, .707107, .707107, 0, 0, 0, -9.8, 0, 0, 0, s)


def reply(data):
    global cycle, mode
    op, p = data[1], data[4:]
    calls.append(op)
    n = width = status = flags = 0
    payload = b''
    if op == 33:
        payload = struct.pack('<BHI', 15, 1418, 1000000)
    elif op == 1:
        status = 0 if p[0] in regs else 3
    elif op == 17:
        flags, payload = 1, motion()
    elif op == 18:
        i, addr, value = p
        assert regs[i][40] == 0 and addr in (5, 8, 33)
        regs[i][addr] = value
        if addr == 5:
            assert value not in regs
            regs[value] = regs.pop(i)
    elif op == 130:
        addr, width, n = p[:3]
        for i in p[3:]:
            payload += bytes([i, 0, 0, 0, 0]) + regs[i][addr:addr+width]
    elif op == 131:
        addr, w, num = p[:3]
        assert len(p) == 3 + (w+1)*num and addr != 6
        rows = {}
        for k in range(3, len(p), w+1):
            i, value = p[k], p[k+1:k+1+w]
            rows[i] = bytes(value)
            a = regs[i]
            if addr == 31:
                assert not a[40] and not a[55]
                pos = struct.unpack_from('<H', a, 56)[0]
                old = agent.smag(struct.unpack_from('<H', a, 31)[0])
                new = agent.smag(int.from_bytes(value, 'little'))
                a[56:58] = struct.pack('<H', (pos + old - new) % 4096)
            if addr == 42:
                assert w == 6
                a[40] = 1
                a[56:58] = value[:2]
            a[addr:addr+w] = value
        writes.append((addr, rows))
    elif op == 3:
        assert p == bytes([254, 40, 0, 0])
        for a in regs.values():
            a[40] = 0
    elif op == 32:
        assert p[:6] == bytes([15, 0, 0, 0, 0, 0])
        cycle += 1
        n, width, flags = p[6], 15, 1
        payload = bytes(5)
        for i in p[7:]:
            regs[i][58:60] = struct.pack('<H', 32768+cycle)
            payload += bytes(4) + regs[i][56:71]
        payload += motion()
    else:
        raise AssertionError(op)
    out = data[:4] + struct.pack('<BBIIHBBB', status, 0, 1000, cycle, (1 << n)-1, n, width, flags) + payload
    if mode == 'seq':
        out[2] ^= 1
    if mode == 'short':
        out.append(1)
    pkt = encode(out)
    if mode == 'crc':
        pkt[-1] ^= 1
    if mode != 'timeout':
        os.write(master, b'\xff\xff' + pkt[:9])
        os.write(master, pkt[9:])


def peer():
    pending = bytearray()
    while True:
        select.select([master], [], [])
        pending.extend(os.read(master, 4096))
        while len(pending) >= 5:
            length = 1 + pending[3] + 128 * pending[4]
            if len(pending) < length:
                break
            reply(decode(pending[:length]))
            del pending[:length]


threading.Thread(target=peer, daemon=True).start()
subprocess.run([sys.argv[2]], check=True)
goals = [rows for addr, rows in writes if addr == 42]
assert [len(x) for x in goals] == [15, 14, 1, 15]
assert 10 not in goals[1] and list(goals[2]) == [10]
assert all(v == struct.pack('<HHH', 2058, 2000, 250) for v in goals[1].values())
assert all(not a[40] and a[50] == 4 and a[51] == 0 for a in regs.values())
assert [a for a, _ in writes[:5]] == [40, 48, 44, 50, 50]
print("RobotIo feedback, status, current, delayed velocity, stale, hold, limp and gains OK")

agent.robotd_pids = lambda: []
with tempfile.TemporaryDirectory() as tmp:
    path = pathlib.Path(tmp)/'duck.toml'
    path.write_text(f'[bus]\njoint_ids = {ids}\njoint_signs = {[1]*15}\njoint_offsets = {[0]*15}\n'
                    'current_ma_per_count = 0.65\nimu = true\n')
    agent.Ctx.config, agent.Ctx.cfg_path = agent.load_config(str(path))
    assert len(agent.op_scan(dict(lo=1, hi=16))['found']) == 15
    assert agent.op_scan(dict(lo=200, hi=200))['found'][0]['imu']
    assert agent.op_test_imu(dict(seconds=0.1))['ok']
    assert agent.op_test_bus(dict(rounds=5))['ok']
    agent.op_set_id(dict(id=1, new_id=17))
    assert agent.op_wiz_configure(dict(cur_id=17, new_id=1, baud=1000000, unload=5))['ok']
    assert agent.op_wiz_verify(dict(id=1, unload=5))['ok']
    assert agent.op_remap_ids(dict(moves=[[1, 2], [2, 1]]))['ok']
    assert agent.op_write_joint_ids(dict(ids=ids))['ok']
    with patch('os.sync'):
        saved = agent.op_center_calibration(dict(ids=ids, base_signs=[1]*15, base_offsets=[0]*15,
                                                  signs=[1]*15, offsets=[10]*15))
    assert saved['offsets'] == [0]*15 and regs[1][56:58] == b'\x00\x08'
    assert agent.op_wiggle(dict(id=1))['ok']
    agent.op_torque(dict(id=1, on=1))
    agent.op_relax_all({})
    assert not regs[1][40]
    print("Python scan, IMU, health, mapping, EEPROM, wiggle, torque and relax OK")

for mode_name in ('crc', 'seq', 'short', 'timeout'):
    bus = agent.open_bus()
    try:
        agent.open_bus()
        raise AssertionError("double open")
    except agent.BusError:
        pass
    mode = mode_name
    n = len(calls)
    for _ in range(2):
        try:
            bus.write(1, 42, [0, 8, 100, 0, 12, 0])
            raise AssertionError("write succeeded")
        except RuntimeError as e:
            assert '交接' in str(e)
    bus.close()
    try:
        agent.open_bus()
        raise AssertionError("re-opened")
    except agent.BusError as e:
        assert '交接' in str(e)
    time.sleep(.01)
    assert calls[n:] == [131] and mark.stat().st_size == 1
    mark.write_bytes(b'')  # simulated cold reset
    mode = ''
print("Invalid CRC, sequence, length, missing completion: no regrant across reopen OK")

# The unmodified release executable, with a test-only build of the shared
# library that opens our PTY. No --fake, no systemd and no physical devices.
if len(sys.argv) > 3:
    import json
    import signal
    import socket

    client = work / 'daemon.sock'
    cycle = 100
    writes.clear()
    calls.clear()

    def rpc(method):
        with socket.socket(socket.AF_UNIX) as sock:
            sock.settimeout(2)
            sock.connect(str(client))
            sock.sendall(json.dumps(dict(method=method, jsonrpc='2.0', id=1, params={})).encode()+b'\n')
            return json.loads(sock.makefile().readline())['result']

    proc = subprocess.Popen(['qemu-aarch64', '-L', '/usr/aarch64-linux-gnu',
                             '-E', 'LD_LIBRARY_PATH='+str(work/'arm'), sys.argv[3],
                             '--params', sys.argv[4], '--socket', str(client)])
    try:
        for _ in range(100):
            if cycle > 155:
                break
            time.sleep(.05)
        assert cycle > 155 and not any(a == 42 for a, _ in writes)
        assert not any(a[40] for a in regs.values())
        assert [regs[i][50] for i in (1, 4, 6, 7, 8)] == [8, 10, 10, 8, 5]
        time.sleep(2.4)
        assert rpc("robot.health")["imu"]["ready"]
        assert rpc("robot.init")["accepted"]
        time.sleep(2.5)
        assert len([r for a, r in writes if a == 42]) > 75
        assert regs[1][40]
        assert rpc("robot.relax")["accepted"]
        time.sleep(.2)
        assert not any(a[40] for a in regs.values())
        mode = "timeout"
        time.sleep(.15)
        n = len(calls)
        time.sleep(.25)
        assert len(calls) == n and mark.stat().st_size == 1
        print("ARM64 Gateway startup, r16 gains, init, relax and loss of handover OK")
    finally:
        proc.send_signal(signal.SIGTERM)
        proc.wait(timeout=5)

port.unlink()
