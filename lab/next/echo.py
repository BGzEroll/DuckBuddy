"""板上同一段参考信号比较自适应消回声。只输出误差和同步统计。"""

import ctypes as c
import sys
import time

import numpy as np

lib = c.CDLL("libspeexdsp.so.1")
lib.speex_echo_state_init.restype = c.c_void_p
lib.speex_echo_state_init.argtypes = [c.c_int, c.c_int]
lib.speex_echo_state_destroy.argtypes = [c.c_void_p]
lib.speex_echo_ctl.argtypes = [c.c_void_p, c.c_int, c.c_void_p]
lib.speex_echo_cancellation.argtypes = [c.c_void_p] * 4
lib.speex_echo_cancellation.restype = None


def speex(x, y, block, taps):
    st = lib.speex_echo_state_init(block, taps)
    assert st
    # SPEEX_ECHO_SET_SAMPLING_RATE
    assert lib.speex_echo_ctl(st, 24, c.byref(c.c_int(16000))) == 0
    a, b = [
        np.ascontiguousarray(np.rint(u).clip(-32767, 32767), dtype="<i2")
        for u in (x, y)
    ]
    out = np.empty_like(a)
    cost = []
    for i in range(0, len(a), block):
        t = time.process_time_ns()
        lib.speex_echo_cancellation(
            st, b.ctypes.data + i * 2, a.ctypes.data + i * 2, out.ctypes.data + i * 2
        )
        cost.append(time.process_time_ns() - t)
    lib.speex_echo_state_destroy(st)
    return (
        out.astype(float),
        sum(cost) / 1e9 / (len(x) / 16000) * 100,
        np.percentile(cost, 99) / 1000,
    )


def nlms(x, y, taps):
    data = np.lib.stride_tricks.sliding_window_view(np.pad(x, (taps - 1, 0)), taps)
    coeff = np.zeros(taps)
    err = np.empty_like(x)
    t = time.process_time()
    for i in range(len(x)):
        z = data[i]
        err[i] = y[i] - coeff @ z
        coeff += (0.12 * err[i] / (1e3 + z @ z)) * z
    return err, (time.process_time() - t) / (len(x) / 16000) * 100


def rms(x):
    return np.sqrt(np.mean(x * x))


def evaluate(channel, x, y):
    # 丢弃前半段收敛区，所有后端比较同一后半段。
    assert len(x) == len(y) and len(x) % 160 == 0
    test = slice(len(x) // 2, len(x) - 320)
    for alg, taps in [("speex", 512), ("speex", 2048), ("nlms", 128)]:
        if alg == "speex":
            err, cpu, p99 = speex(x, y, 160, taps)
        else:
            err, cpu = nlms(x, y, taps)
            p99 = 0
        erle = 20 * np.log10(rms(y[test]) / max(rms(err[test]), 1e-9))
        print(
            "result",
            channel,
            alg,
            taps,
            "attenuation_db",
            round(erle, 3),
            "cpu_pct",
            round(cpu, 3),
            "p99_us",
            round(p99, 2),
        )


rng = np.random.default_rng(733)
x = rng.standard_normal(25600) * 480
evaluate(
    "synthetic",
    x,
    0.5 * np.roll(x, 16) + 0.18 * np.roll(x, 104) + rng.normal(0, 3, len(x)),
)
if sys.argv[1] == "sim":
    sys.exit()
import subprocess as sp
import threading


def band(signal):
    f = np.fft.rfft(signal)
    hz = np.fft.rfftfreq(len(signal), 1 / 48000)
    f[(hz < 500) | (hz > 5900)] = 0
    return np.fft.irfft(f)


def corr(a, b):
    return np.fft.irfft(np.fft.rfft(a, 262144) * np.fft.rfft(b, 262144).conj())


period = int(sys.argv[1])
tone = band(rng.normal(size=76800))
tone *= np.minimum(
    1, np.minimum(np.arange(len(tone)), np.arange(len(tone))[::-1]) / 1200
)
tone = np.rint(tone * 156 / np.max(abs(tone))).astype("<i2")
ref = np.pad(tone, (7200, 4800))
args = [
    "-D",
    "hw:1,0",
    "-c2",
    "-r48000",
    "-t",
    "raw",
    "-f",
    "S16_LE",
    "--period-size",
    str(period),
    "--buffer-size",
    str(4 * period),
]
cap = sp.Popen(["arecord", *args, "-d3"], stdout=sp.PIPE)
pre = cap.stdout.read(15360 * 4)
play = sp.Popen(["aplay", *args], stdin=sp.PIPE)
thread = threading.Thread(target=play.communicate, args=(ref.repeat(2).tobytes(),))
thread.start()
raw = pre + cap.stdout.read()
thread.join()
assert cap.wait() == 0 and play.returncode == 0
data = np.frombuffer(raw, "<i2").reshape(-1, 2).astype(float)
peaks = []
channels = []
for i, y in enumerate(data.T):
    filtered = band(y)
    # 用已知的参考前后两段单独估算有效起点，检查相对漂移。
    delay = []
    for j in [0, 48000]:
        a = corr(filtered, ref[7200 + j : 7200 + j + 24000])
        start = 15360 + 7200 + j
        delay.append(int(np.argmax(abs(a[start : start + 8000]))))
    print("mic", i, "delay_samples", *delay, "drift_samples", delay[1] - delay[0])
    peaks.append(delay[0])
    k = 15360 + 7200 + delay[0] - 48
    channels.append(filtered[k : k + len(tone)])
    evaluate(i, band(tone)[::3], channels[-1][::3])
a, b = channels
cross = np.fft.rfft(a) * np.conj(np.fft.rfft(b))
phat = np.fft.irfft(cross / np.maximum(abs(cross), np.max(abs(cross)) * 0.001))
lags = np.arange(-12, 13)
print(
    "delay_LR",
    peaks[0] - peaks[1],
    "aligned_gcc_phat",
    lags[np.argmax(abs(phat[lags]))],
    "sum_rms",
    round(rms(0.5 * (a + b)), 2),
    "diff_rms",
    round(rms(0.5 * (a - b)), 2),
)
