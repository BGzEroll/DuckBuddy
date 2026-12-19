"""PDB 共享总线主机编解码。每次只授予一笔事务，等待合法完成帧后才能再次发送。"""
from binascii import crc_hqx
from struct import pack, unpack_from

PING, READ, WRITE, REG_WRITE, ACTION = range(1, 6)
EXCHANGE, IMU, CONFIGURE, INFO, HEALTH = 32, 17, 18, 33, 34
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


def exchange(seq, ids, slow_mask=0):
    """SWD 回显测试用的只读 v2 请求，正式主机入口见 pdb.h。"""
    ids = bytes(ids)
    return frame(EXCHANGE, seq, pack("<BBHHB", 6, 0, 0, slow_mask, len(ids)) + ids)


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
    out = dict(status=status, device_error=err, granted_us=grant, sequence=group,
               updated=mask, feedback=[], slow=[])
    offset = 19
    if op in (INFO, HEALTH):
        out["data"] = bytes(raw[offset:-2])
        return out
    slow_mask = extra = 0
    if op == EXCHANGE:
        written, slow_mask, extra = unpack_from("<HHB", raw, offset)
        out.update(written=written, slow_mask=slow_mask)
        offset += 5
    for i in range(n):
        if op == EXCHANGE:
            device = i
        else:
            device = raw[offset]
            offset += 1
        stamp, = unpack_from("<I", raw, offset)
        offset += 4
        out["feedback"].append((device, stamp, bytes(raw[offset:offset+width])))
        offset += width
    for i in range(n):
        if slow_mask & (1 << i):
            stamp, = unpack_from("<I", raw, offset)
            offset += 4
            out["slow"].append((i, stamp, bytes(raw[offset:offset+extra])))
            offset += extra
    if flags & 1:
        out["tick_us"], = unpack_from("<f", raw, offset)
        out["axes"] = unpack_from("<QI7fI", raw, offset + 4)
        out["fusion"] = unpack_from("<QI11fI", raw, offset + 48)
        offset += 108
    if offset + 2 != len(raw):
        raise ValueError("载荷长度错误")
    return out
