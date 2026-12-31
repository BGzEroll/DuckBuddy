"""解包板端实际样本。索引按 robot.h，而非舵机数值顺序。"""

from pathlib import Path
import sys
import numpy as np

ids = [10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 15, 16, 17, 18, 19]
unit = np.pi / 2048


def decode(file, stride=1128):
    raw = Path(file).read_bytes()
    assert len(raw) % stride == 0
    n = len(raw) // stride

    def col(offset, fmt, width=1):
        return np.ndarray(
            (n, width), fmt, buffer=raw, offset=offset, strides=(stride, np.dtype(fmt).itemsize)
        ).copy()

    j = np.ndarray((n, 15, 5), "<f8", buffer=raw, offset=32, strides=(stride, 48, 8))
    return dict(
        joints=j,
        time=col(0, "<u8", 3),
        tick=col(24, "<u4"),
        gyro=col(872, "<f8", 3),
        gravity=col(928, "<f8", 3),
        imu=col(752, "<u8", 2),
        sent=col(952, "<f8", 15),
        stat=col(1072, "<u4", 7),
        mask=col(1100, "<u2", 3),
        end=col(1112, "<u8"),
        result=col(1120, "<i4"),
        index=col(1124, "<u4"),
    )


def extract(data, path):
    n = 181
    t = data["time"][:n]
    assert len(t) == n and np.all(data["index"][:n, 0] == np.arange(n))
    assert data["result"][0, 0] == 2 and np.all(data["result"][1:n] == 1)
    assert (data["mask"][:n] == [0x802, 0x802, 0]).all()
    assert np.all(data["stat"][:n, 0] == data["tick"][:n, 0]) and not data["stat"][:n, 2:].any()
    assert np.all(np.diff(data["tick"][:n, 0]) == 1)
    assert np.all(np.diff(data["imu"][:n].astype("int64"), axis=0) > 0)
    g = data["gravity"][:n]
    fields = {
        "t_us": (t[:, 0] - t[0, 0]) * 0.001,
        "read_us": (t[:, 2] - t[:, 0]) * 0.001,
        "end_us": (data["end"][:n, 0] - t[:, 0]) * 0.001,
        "pitch": np.degrees(np.arcsin(g[:, 0])),
        "roll": np.degrees(np.arctan2(-g[:, 1], -g[:, 2])),
    }
    for i in [11, 16]:
        j = ids.index(i)
        q, v, ma, reg, vin = data["joints"][:n, j].T
        sent = data["sent"][:n, j]
        assert np.array_equal(reg[1:], sent[:-1])
        for name, x in zip(["sent", "reg", "q", "speed", "mA", "V"], [sent, reg, q, v, ma, vin]):
            fields[f"{name}{i}"] = np.rint(2048 - x / unit) if name in ("sent", "reg", "q") else x
    np.savetxt(
        path,
        np.array(list(fields.values())).T,
        delimiter=",",
        header=",".join(fields),
        comments="",
        fmt="%.10g",
    )
    for k in ("read_us", "end_us"):
        print(k, "P50 P99 max (normal)", np.percentile(fields[k][1:], [50, 99, 100]))
    print("period us", np.percentile(np.diff(fields["t_us"]), [0, 50, 99, 100]))


def previous(data, path):
    # 上轮右脚跟进前的完整带载数据，仅用于独立迁移检查。
    ix = (data["tick"][:, 0] >= 1440) & (data["tick"][:, 0] < 1590)
    assert ix.sum() == 150 and np.all(data["mask"][ix, 1] == 0x7DFF)
    assert np.all(np.diff(data["tick"][ix, 0]) == 1)
    q, v, ma, reg, vin = data["joints"][ix].transpose(2, 0, 1)
    g = data["gravity"][ix]
    angle = np.stack([np.arcsin(g[:, 0]), np.arctan2(-g[:, 1], -g[:, 2])], axis=1)
    active = np.arange(15) != 9
    sent = data["sent"][ix][:, active]
    # 大步长时颈部回读可能仍在途中，保留两列，不用回读替换发送指令。
    delta = np.rint((reg[1:, active] - sent[:-1]) / unit)
    for i, j in zip(*np.nonzero(delta)):
        print("target difference", int(data["tick"][ix][i + 1, 0]), np.array(ids)[active][j], delta[i, j])
    np.savez(
        path,
        q=q[:, active],
        v=v[:, active],
        ma=ma[:, active],
        vin=vin[:, active],
        sent=sent,
        angle=angle,
        reg=reg[:, active],
        w=data["gyro"][ix],
    )


if __name__ == "__main__":
    if sys.argv[1] == "previous":
        previous(decode(sys.argv[2], 1136), sys.argv[3])
    else:
        extract(decode(sys.argv[1]), sys.argv[2])
