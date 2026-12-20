"""只在内存分析立体声。合成测试音峰值小于满幅的 0.3%。"""

import subprocess as sp
import sys
import threading
import time

import numpy as np

rate = 48000
period = int(sys.argv[1])
args = [
    "-D",
    "hw:1,0",
    "-t",
    "raw",
    "-c2",
    "-f",
    "S16_LE",
    "-r",
    str(rate),
    "--period-size",
    str(period),
    "--buffer-size",
    str(period * 4),
]
# 加窗、限幅、带限伪随机序列
rng = np.random.default_rng(733)
x = rng.normal(size=rate // 2)
s = np.fft.rfft(x)
s[:200] = 0
s[3200:] = 0
x = np.fft.irfft(s) * np.hanning(x.size)
x = np.rint(x * (90 / np.max(abs(x)))).astype("<i2")
tone = np.pad(x, (rate // 8, rate // 4))
t = time.monotonic_ns()
cap = sp.Popen(["arecord", *args, "-d", "2"], stdout=sp.PIPE)
pre = cap.stdout.read(period * 4 * 30)
play_time = time.monotonic_ns()
play = sp.Popen(["aplay", *args], stdin=sp.PIPE)


def send():
    play.stdin.write(np.repeat(tone, 2).tobytes())
    play.stdin.close()


writer = threading.Thread(target=send)
writer.start()
raw = pre + cap.stdout.read()
writer.join()
assert cap.wait() == 0 and play.wait() == 0
end = time.monotonic_ns()
y = np.frombuffer(raw, dtype="<i2").astype(float).reshape(-1, 2)
y -= np.mean(y, axis=0)
print(
    "period",
    period,
    "frames",
    len(y),
    "elapsed_ms",
    (end - t) / 1e6,
    "play_offset_ms",
    (play_time - t) / 1e6,
)


# 频域互相关，估计声学回环。有效性依赖主峰相对噪声。
def corr(a, b):
    n = 1 << (len(a) + len(b) - 1).bit_length()
    return np.fft.irfft(np.fft.rfft(a, n) * np.fft.rfft(b, n).conj())


peaks = []
for ch in y.T:
    c = corr(ch, tone)[: len(y) - len(tone)]
    k = np.argmax(abs(c))
    peaks.append(k)
    print(
        "rms",
        round(np.std(ch), 2),
        "peak",
        round(max(abs(ch)), 2),
        "lag_samples",
        k,
        "after_preread_ms",
        round(1000 * (k - 30 * period) / rate, 3),
        "peak/rms",
        round(abs(c[k]) / (np.std(c) + 1e-10), 2),
    )
c = corr(*y.T)
coh = np.corrcoef(y.T)[0, 1]
lags = np.arange(-12, 13)
print(
    "L-R_samples",
    lags[np.argmax(abs(c[lags]))],
    "matched_L-R",
    peaks[0] - peaks[1],
    "corr",
    round(coh, 4),
    "mono_rms",
    round(np.std(y.mean(axis=1)), 2),
    "diff_rms",
    round(np.std(y[:, 0] - y[:, 1]), 2),
)


# 以已知回放为参考。去直流后带通，前段拟合 96 抽头 FIR，后段验证并估计到达时间差。
def band(z):
    spec = np.fft.rfft(z)
    hz = np.fft.rfftfreq(len(z), 1 / rate)
    spec[(hz < 450) | (hz > 6000)] = 0
    return np.fft.irfft(spec)


x = band(tone)
taps = 96
mat = np.lib.stride_tricks.sliding_window_view(np.pad(x, (taps - 1, 0)), taps)
train = slice(8000, 18000)
test = slice(18000, 27000)
channels = []
for i, k in enumerate(peaks):
    yy = band(y[:, i])[k + 12 : k + 12 + len(x)]
    if len(yy) != len(x):
        break
    A = mat[train].copy()
    gram = A.T @ A
    h = np.linalg.solve(
        gram + np.eye(taps) * np.mean(np.diag(gram)) * 0.003, A.T @ yy[train]
    )
    expected = mat[test] @ h
    actual = yy[test]
    reduction = 20 * np.log10(
        np.linalg.norm(actual) / np.linalg.norm(actual - expected)
    )
    print("ch", i, "held_out_dB", round(reduction, 2))
    channels.append(actual)
if len(channels) == 2:
    mono = np.mean(channels, axis=0)
    diff = (channels[0] - channels[1]) * 0.5
    print("delay_sum_rms", round(np.std(mono), 2), "null_rms", round(np.std(diff), 2))
