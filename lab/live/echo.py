"""测合装后的喇叭→双麦传递，保持原混音设置。仅统计，不导出 PCM。"""

import subprocess as sp
import threading

import numpy as np

rate = 48000
n = 4096
freq = np.fft.rfftfreq(n, 1 / rate)
use = (freq > 500) & (freq < 5900)
rng = np.random.default_rng(733)
# 每段用相同频带的独立随机相位，保留起止静音。
spectra = use * np.exp(2j * np.pi * rng.random((12, len(freq))))
reference = np.fft.irfft(spectra)
reference = np.rint(reference * 150 / abs(reference).max()).astype("<i2")
x = np.pad(reference.ravel(), (6000, 4800))
args = [
    "-D",
    "hw:1,0",
    "-c2",
    "-r48000",
    "-t",
    "raw",
    "-f",
    "S16_LE",
    "--period-size=256",
    "--buffer-size=1024",
]
cap = sp.Popen(["arecord", *args, "-d2"], stdout=sp.PIPE)
start = cap.stdout.read(12000 * 4)
player = sp.Popen(["aplay", *args], stdin=sp.PIPE)
thread = threading.Thread(target=player.communicate, args=(x.repeat(2).tobytes(),))
thread.start()
raw = start + cap.stdout.read()
thread.join()
assert cap.wait() == 0 and player.returncode == 0
samples = np.frombuffer(raw, "<i2").reshape(-1, 2).astype(float)
# 仅用前半段做延迟估计；按 48 kHz 对齐后下采样至 16 kHz 等效的带宽，评估后半段。
xf = np.fft.rfft(x[: 6000 + n * 6], 131072)
delays = []
for ch in samples.T:
    corr = np.fft.irfft(np.fft.rfft(ch, 131072) * xf.conj())
    k = 12000 + np.argmax(abs(corr[12000:20000]))
    delays.append(k)
print("delay_samples", *delays, "difference", delays[0] - delays[1])


def band(signal):
    spectrum = np.fft.rfft(signal)
    hz = np.fft.rfftfreq(len(signal), 1 / rate)
    spectrum[(hz < 500) | (hz > 5900)] = 0
    return np.fft.irfft(spectrum)


def rms(x):
    return np.linalg.norm(x) / np.sqrt(x.size)


# 同一记录中，前 6 段拟合、后 5 段验证，中间 1 段作间隔。
taps = 512
ref = band(x)[::3]
A = np.lib.stride_tricks.sliding_window_view(np.pad(ref, (taps - 1, 0)), taps)
train = slice(2100, 10000)
test = slice(11650, 18200)
u = A[train].copy()
g = u.T @ u
aligned = []
for i, lag in enumerate(delays):
    ch = samples[:, i]
    print(
        "clip counts before, active, after",
        *[
            int(np.sum(abs(part) >= 32767))
            for part in np.split(ch, [lag + 6000, lag + 6000 + n * 12])
        ],
    )
    y = band(ch)[lag + 30 : lag + 30 + len(x) : 3]
    h = np.linalg.solve(
        g + np.eye(taps) * 0.005 * np.mean(g.diagonal()), u.T @ y[train]
    )
    prediction = A[test] @ h
    actual = y[test]
    aligned.append(actual)
    print(
        "mic",
        i,
        "clipped",
        np.sum(abs(ch) >= 32767),
        "ref_rms",
        round(rms(prediction), 2),
        "input_rms",
        round(rms(actual), 2),
        "residual_rms",
        round(rms(actual - prediction), 2),
        "held_out_dB",
        round(20 * np.log10(rms(actual) / rms(actual - prediction)), 3),
    )
print(
    "sum_rms",
    round(rms((aligned[0] + aligned[1]) / 2), 2),
    "diff_rms",
    round(rms((aligned[0] - aligned[1]) / 2), 2),
)
