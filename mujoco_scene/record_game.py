"""Render the measured game trip. Run verify_game.py first. Requires ffmpeg and a CJK font."""

from pathlib import Path
import subprocess
import math

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from fusion_build import BUILD, ROOT
from heavy_game import HeavyGame
from stairs import TITLES, scene_options, Stage

W, H, FPS = 1280, 800, 25
OUTPUT = ROOT / "preview/game"


def main():
    rows = np.load(BUILD / "trip.npy")
    if rows[-1, 1] != Stage.LANDED:
        raise ValueError("请先通过 verify_game.py 生成完整的台阶记录")
    font_path = next(
        p
        for p in [
            Path("/System/Library/Fonts/Hiragino Sans GB.ttc"),
            Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
        ]
        if p.exists()
    )
    small, big = [ImageFont.truetype(str(font_path), size) for size in [21, 26]]
    game = HeavyGame()
    st = game.stairs
    opts = scene_options()
    cam = mj.MjvCamera()
    mj.mjv_defaultFreeCamera(game.model, cam)
    cmd = [
        "ffmpeg",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{W}x{H}",
        "-r",
        str(FPS),
        "-i",
        "pipe:0",
        "-an",
        "-c:v",
        "libx264",
        "-crf",
        "17",
        "-preset",
        "veryfast",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(OUTPUT / "heavy_game.mp4"),
    ]
    OUTPUT.mkdir(exist_ok=True, parents=True)
    try:
        with mj.Renderer(
            game.model, width=W, height=H, max_geom=3000
        ) as renderer, subprocess.Popen(cmd, stdin=subprocess.PIPE) as ff:

            def frame(action, detail, elapsed, mode):
                renderer.update_scene(game.data, camera=cam, scene_option=opts)
                im = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(im, "RGBA")
                draw.rectangle((0, 0, W, 65), fill=(12, 21, 30, 242))
                draw.text(
                    (26, 32), "GKD_Control    /    Heavy", anchor="lm", font=big, fill="#f1f7ff"
                )
                draw.text((W - 26, 32), mode, anchor="rm", font=small, fill="#7de3d6")
                draw.rectangle((0, H - 68, W, H), fill=(12, 21, 30, 240))
                draw.text((26, H - 34), f"{elapsed:05.2f} s", anchor="lm", font=big, fill="#7de3d6")
                draw.text((174, H - 34), action, anchor="lm", font=big, fill="white")
                draw.text((W - 26, H - 34), detail, anchor="rm", font=small, fill="#dee9f4")
                ff.stdin.write(im.tobytes())

            cam.lookat[:] = [0, 0, 0]
            cam.azimuth, cam.elevation, cam.distance = 90, -90, 13.65
            game.request()
            for _ in range(180):
                x, y = game.flat.data.qpos[:2]
                frame(
                    "自动驶向右侧高台",
                    f"X  {x:+.2f} m      Y  {y:+.2f} m",
                    game.flat.data.time,
                    "全向驾驶    /    3 倍速    ·    12 × 8 m",
                )
                game.drive(60)
                if game.active:
                    game.pause()
                    break
            assert game.active
            cam.azimuth, cam.elevation, cam.distance = -66, -17, 1.90
            for i in range(round(rows[-1, 0] * FPS) + 1):
                st.frame[:] = rows[np.argmin(abs(rows[:, 0] - i / FPS))]
                st.sync(game.wheel_q, game.wheel_phase)
                f = st.frame
                cam.lookat[:] = st.qpos[:3] + [0.045, 0, 0.14]
                frame(
                    TITLES[st.stage],
                    f"俯仰  {math.degrees(f[2]):+.1f}°       "
                    f"左履带  {f[6]:+.2f} m/s       右履带  {f[7]:+.2f} m/s",
                    f[0],
                    "200 mm 台阶    /    仿真原速    ·    双臂随车",
                )
            ff.stdin.close()
            if ff.wait() != 0:
                raise RuntimeError("视频导出失败")
    finally:
        game.close()


if __name__ == "__main__":
    main()
