"""直接绑定镜像自带 GStreamer C API，无需开发包。合成图像，不落盘。"""

import ctypes as c
import resource
import sys
import time

from suite import changes, irq_counts

gst = c.CDLL("libgstreamer-1.0.so.0")
obj = c.CDLL("libgobject-2.0.so.0")
P, I, S = c.c_void_p, c.c_int, c.c_char_p


def fn(lib, name, res, *args):
    f = getattr(lib, name)
    f.restype = res
    f.argtypes = args
    return f


fn(gst, "gst_init", None, P, P)(None, None)
codec, w, h, fps, n, decode = sys.argv[1:7]
enc, parse, dec = {
    "avc": ("omxh264videoenc", "h264parse", "omxh264dec"),
    "hevc": ("omxhevcvideoenc", "h265parse", "omxhevcvideodec"),
    "jpeg": ("omxmjpegvideoenc", "jpegparse", "omxmjpegvideodec"),
    "soft": ("openh264enc", "h264parse", "openh264dec"),
}[codec]
live = "true" if int(fps) else "false"
fmt = "I420" if codec == "soft" else "NV12"
line = f"videotestsrc num-buffers={n} pattern=ball is-live={live} ! video/x-raw,format={fmt},width={w},height={h},framerate={int(fps) or 30}/1 ! {enc} name=encoder ! {parse} ! "
if int(decode):
    line += dec + " ! "
line += "fakesink name=end sync=false signal-handoffs=true"
err = P()
pipe = fn(gst, "gst_parse_launch", P, S, P)(line.encode(), c.byref(err))
if err.value:
    raise RuntimeError(line)
sink = fn(gst, "gst_bin_get_by_name", P, P, S)(pipe, b"end")
bus = fn(gst, "gst_element_get_bus", P, P)(pipe)
state = fn(gst, "gst_element_set_state", I, P, I)
pop = fn(gst, "gst_bus_timed_pop_filtered", P, P, c.c_uint64, I)
size = fn(gst, "gst_buffer_get_size", c.c_size_t, P)
frames = []


@c.CFUNCTYPE(None, P, P, P, P)
def record(s, b, p, d):
    frames.append((time.monotonic_ns(), size(b)))


fn(obj, "g_signal_connect_data", c.c_ulong, P, S, P, P, P, I)(
    sink, b"handoff", record, None, None, 0
)
# 通过下游事件探针在 EOS 进入编码器前给最后一帧留出排空时间。
if len(sys.argv) > 7:
    encobj = fn(gst, "gst_bin_get_by_name", P, P, S)(pipe, b"encoder")
    pad = fn(gst, "gst_element_get_static_pad", P, P, S)(encobj, b"sink")

    class Probe(c.Structure):
        _fields_ = [("type", I), ("id", c.c_ulong), ("data", P)]

    event_type = fn(gst, "gst_event_type_get_name", S, I)

    @c.CFUNCTYPE(I, P, c.POINTER(Probe), P)
    def drain(p, info, d):
        # AArch64 GstEvent 以 64 B GstMiniObject 起始。
        if event_type(I.from_address(info.contents.data + 64).value) == b"eos":
            time.sleep(float(sys.argv[7]))
        return 1

    fn(gst, "gst_pad_add_probe", c.c_ulong, P, I, P, P, P)(
        pad, 1 << 6, drain, None, None
    )
before = irq_counts()
t = time.monotonic_ns()
cpu = time.process_time_ns()
assert state(pipe, 4) != 0
msg = pop(bus, int((int(n) / (int(fps) or 10) + 10) * 1e9), 3)
end = time.monotonic_ns()
cost = time.process_time_ns() - cpu
state(pipe, 1)
print("#", line)
print(
    "# frames",
    len(frames),
    "wall_ns",
    end - t,
    "cpu_ns",
    cost,
    "rss_kib",
    resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
    "irqs",
    changes(before),
)
print("ns,bytes")
for ts, b in frames:
    print(ts - t, b, sep=",")
if not msg or len(frames) != int(n):
    sys.exit(2)
