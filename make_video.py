"""Record the delivery mission to a video (needs ffmpeg).

    python make_video.py --bed 4                 # writes docs/medidog_bed4.mp4 and docs/medidog_bed4.gif

Walking is sped up 4x, arm work 1.5x. A caption shows the current mission step.
On a computer without a screen, run it with MUJOCO_GL=egl (or osmesa).
"""

from __future__ import annotations

import argparse
import math
import subprocess
from pathlib import Path

import mujoco
import numpy as np

from deliver import Mission
from walk import Sim

ROOT = Path(__file__).resolve().parent
FPS = 25
WALK_SPEED, ARM_SPEED = 4.0, 1.5


def srt_time(t):
    h, rem = divmod(t, 3600)
    m, s = divmod(rem, 60)
    return f"{int(h):02d}:{int(m):02d}:{int(s):02d},{int(round((s % 1) * 1000)):03d}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bed", type=int, choices=range(1, 7), default=4)
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=540)
    ap.add_argument("--out", type=Path, default=None, help="output .mp4 (default docs/medidog_bed<N>.mp4)")
    ap.add_argument("--no-gif", action="store_true")
    args = ap.parse_args()
    out = args.out or ROOT / "docs" / f"medidog_bed{args.bed}.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)

    sim = Sim(["dock"])
    sim.follower = None
    captions = []                                  # (video time, text)
    video_time = [0.0]

    def log(msg):
        print(f"[{sim.data.time:6.1f}s] {msg}", flush=True)
        text = msg.strip()
        text = text[0].upper() + text[1:]
        captions.append((video_time[0], text))

    mission = Mission(sim, args.bed, log)
    steps = mission.run()

    model = sim.model
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, args.width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, args.height)
    model.vis.headlight.ambient[:] = [0.35, 0.35, 0.35]     # brighter than the default for video
    model.vis.headlight.diffuse[:] = [0.6, 0.6, 0.6]
    renderer = mujoco.Renderer(model, args.height, args.width)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    view = None                                    # smoothed [x, y, z, distance, azimuth, elevation]

    raw = out.with_suffix(".raw.mp4")
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{args.width}x{args.height}", "-r", str(FPS), "-i", "-",
         "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", str(raw)],
        stdin=subprocess.PIPE)

    step_count = 0
    finished_at = None
    while True:
        next(steps)
        sim.step()
        step_count += 1
        if mission.result is not None and finished_at is None:
            finished_at = sim.data.time
        if finished_at is not None and sim.data.time > finished_at + 1.5:
            break
        if sim.data.time > 400 or sim.fallen:
            print("stopped: time limit or Spot fell")
            break

        arm_work = mission.hold is not None
        speed = ARM_SPEED if arm_work else WALK_SPEED
        every = max(1, round(speed / (FPS * sim.rb.step_dt)))
        if step_count % every:
            continue

        x, y, yaw = sim.rb.base_pose(sim.data)
        z = sim.data.xpos[sim.rb.base_body][2]
        if arm_work:     # side view of Spot and the counter / table
            fx, fy = x + 0.35 * math.cos(yaw), y + 0.35 * math.sin(yaw)
            target = [fx, fy, 0.85, 2.2, math.degrees(yaw) + 125, -22]
        else:            # behind Spot, looking where it walks
            target = [x, y, z, 4.5, math.degrees(yaw), -62]   # above the 2.9 m walls
        target = np.array(target, dtype=float)
        if view is None:
            view = target.copy()
        else:
            target[4] = view[4] + math.remainder(target[4] - view[4], 360)
            view += 0.12 * (target - view)
        cam.lookat[:] = view[:3]
        cam.distance, cam.azimuth, cam.elevation = view[3], view[4], view[5]
        renderer.update_scene(sim.data, camera=cam)
        ffmpeg.stdin.write(renderer.render().tobytes())
        video_time[0] += 1.0 / FPS

    ffmpeg.stdin.close()
    ffmpeg.wait()

    # burn in captions
    srt = out.with_suffix(".srt")
    title = f"MediDog: deliver medicine to BED-{args.bed}"
    entries = [(0.0, title)] + captions
    lines = []
    for i, (t, text) in enumerate(entries):
        end = entries[i + 1][0] if i + 1 < len(entries) else video_time[0]
        if end - t < 0.05:
            continue
        lines += [str(len(lines) // 4 + 1), f"{srt_time(t)} --> {srt_time(end)}", text, ""]
    srt.write_text("\n".join(lines))
    style = "FontName=DejaVu Sans,FontSize=20,PrimaryColour=&H00FFFFFF,OutlineColour=&H80000000,BorderStyle=3,Outline=1,Shadow=0,MarginV=18"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(raw),
                    "-vf", f"subtitles={srt.name}:force_style='{style}'",
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "24", "-movflags", "+faststart", out.name],
                   check=True, cwd=out.parent)
    raw.unlink()
    srt.unlink()
    print("wrote", out)

    if not args.no_gif:
        gif = out.with_suffix(".gif")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(out), "-vf",
                        "fps=8,scale=400:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=64[p];[b][p]paletteuse=dither=bayer:bayer_scale=4",
                        str(gif)], check=True)
        print("wrote", gif)


if __name__ == "__main__":
    main()
