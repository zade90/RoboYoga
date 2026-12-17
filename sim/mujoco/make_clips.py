"""Render the exercise blocks for one robot and cut 15-20 s clips (MP4 + GIF) of the key moments.

    python make_clips.py --robot k1
"""
import argparse
import subprocess

import imageio_ffmpeg

import care_sim as cs

CLIPS = [  # (file, first spoken line that starts the clip, seconds)
    ("1_mountain_breath", "As you breathe in through your nose", 19),
    ("1b_neck_turns", "Now, keeping your shoulders still", 16),
    ("2_cat_cow", "Breathe in, chest forward, cow.", 20),
    ("3_twist", "Breathe in and sit tall. As you breathe out", 18),
    ("4a_march", "Gently lift your right knee", 16),
    ("4b_leg_extension", "Now slowly straighten your right leg", 20),
    ("5_warrior2", "Breathe in, and lift both arms out", 18),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", default="k1")
    a = ap.parse_args()
    cs.use_robot(a.robot)
    tl = cs.Timeline(cs.PROTO, 2.0)
    ids = [s[0] for s in tl.secs]
    t0, t1 = tl.secs[ids.index("B1_mountain_breath")][2], tl.secs[ids.index("B6_relaxation")][2]
    out_dir = cs.ROOT / "sim/renders"
    full = out_dir / f"exercise_blocks_{a.robot}.mp4"
    cs.render_video(tl, str(full), t0, t1, fps=24)
    clip_dir = out_dir / f"clips_{a.robot}"
    clip_dir.mkdir(exist_ok=True)
    ff = imageio_ffmpeg.get_ffmpeg_exe()
    for name, line, dur in CLIPS:
        start = next(c[0] for c in tl.caps if c[2].startswith(line)) - t0 - 0.5
        base = [ff, "-nostdin", "-v", "error", "-y", "-ss", f"{start:.1f}", "-t", str(dur), "-i", str(full)]
        subprocess.run(base + ["-vf", "scale=960:-2", "-c:v", "libx264", "-crf", "26", "-pix_fmt", "yuv420p",
                               "-an", str(clip_dir / f"{name}.mp4")], check=True)
        subprocess.run(base + ["-vf", "fps=10,scale=480:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];"
                               "[b][p]paletteuse=dither=bayer", str(clip_dir / f"{name}.gif")], check=True)
        print("clip", name, f"@{start:.1f}s")


if __name__ == "__main__":
    main()
