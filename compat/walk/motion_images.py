"""Render the indicated direction once, hold the end pose, then reset."""

import math
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "build/bring/src/tools/joint_align"))
import server as align

# Look from the moving leg's side. Positive angles always use the r16 axis.
views = [
    (215, -43),
    (180, -6),
    (258, -5),
    (258, -5),
    (258, -5),
    (255, -4),
    (255, -4),
    (215, -36),
    (180, -6),
    (262, -5),
    (145, -43),
    (180, -6),
    (102, -5),
    (102, -5),
    (102, -5),
]


def render(model, joints, folder):
    model.vis.headlight.ambient[:] = 0.52
    model.vis.headlight.diffuse[:] = 0.53
    model.vis.headlight.specular[:] = 0.08
    model.vis.quality.offsamples = 2
    data = mj.MjData(model)
    cam = mj.MjvCamera()
    options = mj.MjvOption()
    options.geomgroup[:] = 0
    options.geomgroup[2] = 1
    with mj.Renderer(model, height=400, width=600) as renderer:
        for i, name in joints:
            joint = model.joint(name)
            bid = joint.bodyid[0]
            # Body indices in the XML tree are depth-first.
            end = bid + 1
            while end < model.nbody and model.body_parentid[end] >= bid:
                end += 1
            head = 5 <= i <= 9
            cam.azimuth, cam.elevation = views[i]
            cam.lookat[:] = [0.02, 0, 0.214] if head else [-0.006, 0, 0.066]
            cam.distance = 0.297 if head else 0.28
            if i == 9:
                cam.lookat[:] = [0.025, 0, 0.228]
                cam.distance = 0.21
            for direction in [1] if i == 9 else [1, -1]:
                frames = []
                for k in range(16):
                    data.qpos[:3] = [0, 0, 0.12]
                    data.qpos[joint.qposadr[0]] = (
                        math.radians(10 if i in (1, 11) else 15)
                        * direction
                        * (1 - math.cos(math.pi * k / 15))
                        / 2
                    )
                    mj.mj_forward(model, data)
                    renderer.update_scene(data, camera=cam, scene_option=options)
                    for geom in renderer.scene.geoms[: renderer.scene.ngeom]:
                        if (
                            geom.objtype == mj.mjtObj.mjOBJ_GEOM
                            and bid <= model.geom_bodyid[geom.objid] < end
                        ):
                            geom.rgba[:3] = geom.rgba[:3] * 0.32 + np.array(
                                [0.05, 0.61, 0.51]
                            )
                    pixels = renderer.render()
                    pixels[~pixels.any(axis=2)] = [23, 37, 52]
                    frames.append(Image.fromarray(pixels))
                path = folder / f"{i}-{'pos' if direction == 1 else 'neg'}.webp"
                frames[0].save(
                    path,
                    save_all=True,
                    append_images=frames[1:],
                    duration=[460] + [65] * 14 + [850],
                    loop=0,
                    quality=87,
                    method=3,
                )
                print(path.name, flush=True)
            data.qpos[joint.qposadr[0]] = 0


def references(folder):
    spec = mj.MjSpec.from_file(align.MODEL)
    spec.meshdir = align.MESHDIR
    render(
        spec.compile(),
        [(j, n) for j, n in enumerate(align.JOINT_NAMES) if j != 9],
        folder,
    )
    # The upstream alignment mesh lacks a jaw. Use DuckBuddy's hinged lower beak.
    render(
        mj.MjModel.from_xml_path(str(root / "model/mjcf/robot.xml")),
        [(9, "beak")],
        folder,
    )
