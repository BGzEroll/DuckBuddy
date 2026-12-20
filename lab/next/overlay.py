import time

from live.bench import camera, measure

for codec in ("avc", "hevc"):
    tag = "grid-sync-" + codec
    with measure(tag, True, True) as (launch, wait):
        tof = launch("taskset -c 3 build/tof 64 15 1 160 overlay", tag + ".tof")
        time.sleep(2.6)
        video = launch(
            camera(6, 1920, 1080, 30, 180, 30, codec + "+grid+yolo+pipe+vk"),
            tag + ".frames",
        )
        wait(video, 16)
        wait(tof, 12)
