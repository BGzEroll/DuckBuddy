from suite import monitor

for codec, w, h, n, dec in [
    ("avc", 1280, 720, 240, 0),
    ("avc", 1920, 1080, 180, 0),
    ("avc", 3840, 2160, 40, 0),
    ("hevc", 1920, 1080, 180, 0),
    ("jpeg", 1280, 720, 90, 0),
    ("avc", 1920, 1080, 180, 1),
    ("hevc", 1920, 1080, 180, 1),
    ("soft", 1280, 720, 90, 0),
]:
    tag = f"video-{codec}-{w}-{dec}"
    with monitor(tag) as (launch, wait):
        p = launch(f"python3 video.py {codec} {w} {h} 0 {n} {dec}", tag + ".txt")
        try:
            wait(p, 20)
        except RuntimeError:
            if p.poll() is None:
                raise
            print(tag, "exit", p.returncode)
