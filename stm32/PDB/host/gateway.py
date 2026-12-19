"""PDB 共享总线主机编解码。每次只授予一笔事务，等待合法完成帧后才能再次发送。"""
from binascii import crc_hqx
from struct import pack, unpack_from

PING, READ, WRITE, REG_WRITE, ACTION = range(1, 6)
EXCHANGE, IMU, CONFIGURE = 16, 17, 18
SYNC_READ, SYNC_WRITE = 0x82, 0x83
ADDRESS = 200


def frame(op, seq, payload=b""):
    body = pack("<BBH", ADDRESS, op, seq) + payload
    body += pack(">H", crc_hqx(body, 0xffff))
    encoded = bytearray(b"\xd5Q\0\0\0")
    code = 4
    for b in body:
        if b != 255:
            encoded.append(b)
            if len(encoded) - code < 255:
                continue
        encoded[code] = 255 - (len(encoded) - code)
        code = len(encoded)
        encoded.append(0)
    encoded[code] = 255 - (len(encoded) - code)
    n = len(encoded)
    if n >= 288:
        raise ValueError("请求过长")
    encoded[2:4] = bytes((n & 127, n >> 7))
    return bytes(encoded)


def exchange(seq, ids=(), targets=(), register=42, imu=True, shared=False):
    """targets 是 (ID, bytes) 对，只传本次要写的目标。默认值为位置、限流、限速三个小端字。"""
    width = {40: 1, 41: 7, 42: 6}[register]
    data = bytearray([imu | (shared << 1), len(ids), len(targets), register, width])
    data.extend(ids)
    for device, value in targets:
        if len(value) != width:
            raise ValueError("目标宽度不符")
        data.append(device)
        data.extend(value)
    return frame(EXCHANGE, seq, data)


def decode(packet, op, seq):
    """完整回复校验，返回原始状态字节及独立接收时刻，微秒计数按 uint32 回绕。"""
    if (len(packet) < 26 or packet[:2] != b"\xd5R" or 255 in packet or
            len(packet) != packet[2] + (packet[3] << 7)):
        raise ValueError("回复头或长度错误")
    raw = bytearray()
    i = 4
    while i < len(packet):
        run = 255 - packet[i]
        if i + run > len(packet):
            raise ValueError("COBS 长度错误")
        raw.extend(packet[i+1:i+run])
        i += run
        if run < 255 and i < len(packet):
            raw.append(255)
    if crc_hqx(raw, 0xffff) or raw[:4] != pack("<BBH", ADDRESS, op, seq):
        raise ValueError("CRC 或请求序号错误")
    status, err, grant, group, mask, n, width, flags = unpack_from("<BBIIHBBB", raw, 4)
    if len(raw) != 21 + n*(5+width) + (108 if flags & 1 else 0):
        raise ValueError("载荷长度错误")
    out = dict(status=status, device_error=err, granted_us=grant, sequence=group,
               updated=mask, shared=bool(flags & 2), feedback=[])
    offset = 19
    for _ in range(n):
        device, stamp = unpack_from("<BI", raw, offset)
        offset += 5
        out["feedback"].append((device, stamp, bytes(raw[offset:offset+width])))
        offset += width
    if flags & 1:
        out["tick_us"], = unpack_from("<f", raw, offset)
        out["axes"] = unpack_from("<QI7fI", raw, offset + 4)
        out["fusion"] = unpack_from("<QI11fI", raw, offset + 48)
    return out


def shared_records(result, responses):
    """传入本次请求与完成帧之间的连续原始状态包，仅在 HAT 实际收到每一包时使用。"""
    records = result["feedback"]
    if not result["shared"] or result["status"] or len(responses) != 21 * len(records):
        raise ValueError("未收到完整共享反馈")
    merged = []
    for i, (device, stamp, _) in enumerate(records):
        pkt = responses[i*21:i*21+21]
        if pkt[:5] != bytes((255, 255, device, 17, 0)) or sum(pkt[2:]) & 255 != 255:
            raise ValueError("共享反馈次序、状态或校验错误")
        merged.append((device, stamp, pkt[5:20]))
    return merged
