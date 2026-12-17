"""CARE chair-yoga physics simulation on the official Booster T1 model (MuJoCo).

  python care_sim.py --viewer                      # interactive 3D, plays the full session
  python care_sim.py --viewer --section B4_legs    # jump to one block
  python care_sim.py --video out.mp4 --section B1_mountain_breath
  python care_sim.py --poses                       # contact sheet of every pose -> sim/renders/poses.png
  python care_sim.py --report                      # physics/safety report for the whole session (no rendering)

Control: joint PD torque, clipped to the official actuator force ranges (like low-level
custom mode on the real robot). Trajectories are min-jerk, stretched so no joint exceeds
CARE velocity caps.
"""
from __future__ import annotations

import argparse
import bisect
import json
import re
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

import scene

ROOT = Path(__file__).resolve().parents[2]
ROBOT = "k1"
LIB = json.loads((ROOT / scene.ROBOTS[ROBOT]["pose_lib"]).read_text())
PROTO = json.loads((ROOT / "protocol/chair_yoga_session.json").read_text())
BASE = LIB["poses"]["seated_tall"]
VCAP = LIB["care_velocity_limits_rad_s"]
RATE = 0.9


def vcap(name):
    for k, v in VCAP.items():
        if k in name:
            return v
    return 0.4


# K1: role gains from the official boosteros joint_control_example.py (full-body custom mode).
_K1_GAINS = (("head_yaw", 40, 2), ("head_pitch", 40, 2), ("shoulder_pitch", 20, 1.5), ("shoulder_roll", 30, 2),
             ("elbow_pitch", 10, 0.5), ("elbow_yaw", 10, 0.5), ("hip_pitch", 250, 15), ("hip_roll", 250, 15),
             ("hip_yaw", 150, 8), ("knee_pitch", 250, 12), ("ankle_pitch", 120, 8), ("ankle_roll", 120, 8))


def joint_gains(n):
    if ROBOT == "k1":
        base = n.removesuffix("_joint")
        for suffix, p, d in _K1_GAINS:
            if base.endswith(suffix):
                return float(p), float(d)
        raise ValueError(n)
    if any(s in n for s in ("hip", "knee", "waist")):
        return 220.0, 11.0
    if "ankle" in n:
        return 80.0, 4.0
    if "aahead" in n:
        return 15.0, 0.75
    return 60.0, 3.0


def use_robot(robot):
    """Switch every global to the given robot's pose library."""
    global ROBOT, LIB, BASE, VCAP
    ROBOT = robot
    LIB = json.loads((ROOT / scene.ROBOTS[robot]["pose_lib"]).read_text())
    BASE = LIB["poses"]["seated_tall"]
    VCAP = LIB["care_velocity_limits_rad_s"]


_K1_NAMES = {"left_shoulder_pitch_joint": "aaleft_shoulder_pitch_joint",
             "right_shoulder_pitch_joint": "aaright_shoulder_pitch_joint"}


def _adapt(p: dict) -> dict:
    """Inline joint dicts in the protocol use T1 names; translate for K1 (no waist)."""
    if ROBOT != "k1":
        return p
    return {_K1_NAMES.get(k, k): v for k, v in p.items() if k != "waist_yaw_joint"}


def full_pose(p):
    q = dict(BASE)
    q.update(LIB["poses"][p] if isinstance(p, str) else _adapt(p))
    return q


# ------------------------------------------------------------------ timeline
def est(text):
    return len(text.split()) / (2.4 * RATE) + 0.3


class Timeline:
    """Same timing model as bridge/engine.py; produces motion segments + captions."""

    def __init__(self, proto, listen_s=6.0):
        self.segs, self.caps, self.secs = [], [], []
        self.q = dict(BASE)
        self.t = 0.0
        self.listen_s = listen_s
        for sec in proto["sections"]:
            self.secs.append((sec["id"], sec.get("exercise", sec["id"]), self.t))
            for st in sec["steps"]:
                self.step(st)
        self.total = self.t

    def move(self, pose, dur, t0):
        tgt = full_pose(pose)
        need = max(1.875 * abs(tgt[k] - self.q[k]) / vcap(k) for k in tgt)
        d = max(dur, need, 0.3)
        self.segs.append((t0, d, dict(self.q), tgt))
        self.q = tgt
        return d

    def steps(self, lst, t0):
        tt = t0
        for s in lst:
            tt += self.move(s["pose"], s["duration_s"], tt) + s.get("hold_s", 0)
        return tt - t0

    def cue(self, m, t0, speech=0.0):
        if not m:
            return 0.0
        if m.get("gesture"):
            g = LIB["gestures"].get(m["gesture"])
            return self.steps(g["steps"], t0) if g else 0.0
        d = max(m.get("duration_s", 3), speech) if m.get("sync") == "with_speech" else m.get("duration_s", 1.5)
        return self.move(m["pose"], d, t0) + m.get("hold_s", 0)

    def say(self, text, m=None, kind="say"):
        text = text.replace("{name_spoken}", "Booster")
        e = est(text)
        md = self.cue(m, self.t, e)
        self.caps.append((self.t, e, text, kind))
        self.t += max(e, md) + PROTO["line_gap_s"]

    def step(self, st):
        ty = st["type"]
        if ty == "wait_for_cue":
            self.cue(st.get("motion"), self.t)
            self.caps.append((self.t, 2, "[waiting for facilitator cue]", "info"))
            self.t += 2
        elif ty in ("say", "return"):
            if st.get("text"):
                self.say(st["text"], st.get("motion"))
            else:
                self.t += self.cue(st.get("motion"), self.t) + 0.5
        elif ty == "hold":
            if st.get("text"):
                self.say(st["text"])
            self.caps.append((self.t, st["seconds"], f"[hold {st['seconds']} s]", "info"))
            self.t += st["seconds"]
        elif ty in ("ask", "checkpoint", "rate", "prompt"):
            self.say(st["text"], st.get("motion") or {"pose": "listen", "duration_s": 1.5})
            w = 4.0 if ty == "prompt" else self.listen_s
            self.caps.append((self.t, w, "(listening...)", "info"))
            self.t += w
            if ty == "prompt":
                self.say(st["move_on"])
        elif ty == "riff":
            self.caps.append((self.t, 3, "[LLM riff]", "info"))
            self.t += 3

    def target(self, t):
        if not hasattr(self, "_starts"):
            self._starts = [s[0] for s in self.segs]
        i = bisect.bisect_right(self._starts, t) - 1
        seg = self.segs[i] if i >= 0 else None
        if seg is None:
            return dict(BASE)
        t0, d, a, b = seg
        s = min((t - t0) / d, 1.0)
        k = 10 * s**3 - 15 * s**4 + 6 * s**5
        return {j: a[j] + (b[j] - a[j]) * k for j in a}

    def caption(self, t):
        c = ""
        for t0, d, text, kind in self.caps:
            if t0 <= t < t0 + d + 0.8:
                c = text
            if t0 > t:
                break
        return c

    def section_at(self, t):
        cur = self.secs[0]
        for s in self.secs:
            if s[2] <= t:
                cur = s
        return cur


# ------------------------------------------------------------------ physics
class Sim:
    def __init__(self):
        self.m = scene.build(ROBOT)
        self.d = scene.seated_initial_qpos(self.m, BASE)
        m = self.m
        self.names = [m.actuator(i).name for i in range(m.nu)]
        self.qadr = np.array([m.joint(n).qposadr[0] for n in self.names])
        self.dadr = np.array([m.joint(n).dofadr[0] for n in self.names])
        self.fr = m.actuator_forcerange.copy()
        kp, kd = [], []
        for n in self.names:
            p, dd = joint_gains(n)
            kp.append(p)
            kd.append(dd)
        self.kp = np.array(kp, float)
        self.kd = np.array(kd, float)
        self.max_tau_frac = np.zeros(m.nu)
        self.settle()

    def set_target(self, q: dict):
        self.tgt = np.array([q[n] for n in self.names])

    def step(self):
        d = self.d
        tau = self.kp * (self.tgt - d.qpos[self.qadr]) - self.kd * d.qvel[self.dadr]
        tau = np.clip(tau, self.fr[:, 0], self.fr[:, 1])
        self.max_tau_frac = np.maximum(self.max_tau_frac, np.abs(tau) / self.fr[:, 1])
        d.ctrl[:] = tau
        mujoco.mj_step(self.m, d)

    def settle(self, seconds=2.0):
        self.set_target(BASE)
        for _ in range(int(seconds / self.m.opt.timestep)):
            self.step()
        self.trunk0 = self.d.qpos[:3].copy()
        self.max_tau_frac[:] = 0

    def health(self):
        d = self.d
        drift = np.linalg.norm(d.qpos[:2] - self.trunk0[:2])
        on_seat = any({self.m.geom(c.geom1).name, self.m.geom(c.geom2).name} & {"seat"} for c in d.contact[: d.ncon])
        feet = sum(1 for c in d.contact[: d.ncon] if "ground" in (self.m.geom(c.geom1).name, self.m.geom(c.geom2).name))
        return drift, on_seat, feet

    def track_err(self):
        return np.abs(self.tgt - self.d.qpos[self.qadr])


# ------------------------------------------------------------------ modes
def run_report(tl):
    sim = Sim()
    dt = sim.m.opt.timestep
    n = int(tl.total / dt)
    worst = {"drift": 0, "off_seat_s": 0, "track": 0, "track_joint": ""}
    per_sec = {}
    t0 = time.time()
    for i in range(n):
        t = i * dt
        sim.set_target(tl.target(t))
        sim.step()
        if i % 25 == 0:
            drift, on_seat, feet = sim.health()
            e = sim.track_err()
            sid = tl.section_at(t)[0]
            ps = per_sec.setdefault(sid, {"drift": 0, "track": 0, "off_seat": 0})
            ps["drift"] = max(ps["drift"], drift)
            ps["track"] = max(ps["track"], float(e.max()))
            if not on_seat:
                ps["off_seat"] += 25 * dt
            if e.max() > worst["track"]:
                worst["track"], worst["track_joint"] = float(e.max()), sim.names[int(e.argmax())]
            worst["drift"] = max(worst["drift"], drift)
    print(f"Simulated {tl.total/60:.1f} min of session in {time.time()-t0:.0f} s wall time\n")
    print(f"{'section':24s} {'trunk drift (cm)':>17s} {'max track err (deg)':>20s} {'off seat (s)':>13s}")
    for k, v in per_sec.items():
        print(f"{k:24s} {v['drift']*100:17.1f} {np.degrees(v['track']):20.1f} {v['off_seat']:13.1f}")
    print(f"\nworst tracking error: {np.degrees(worst['track']):.1f} deg on {worst['track_joint']}")
    print("peak torque as % of official limit (top 6):")
    for j in np.argsort(-sim.max_tau_frac)[:6]:
        print(f"   {sim.names[j]:28s} {sim.max_tau_frac[j]*100:5.0f} %")


def render_poses(out):
    import imageio
    names = [p for p in LIB["poses"] if p not in ("hands_on_thighs",)]
    tiles = []
    sim = Sim()
    r = mujoco.Renderer(sim.m, 300, 260)
    dt = sim.m.opt.timestep
    for p in names:
        sim = Sim()  # fresh, seated, settled
        a, b = dict(BASE), full_pose(p)
        dur = max(3.0, max(1.875 * abs(b[k] - a[k]) / vcap(k) for k in b))
        for i in range(int((dur + 1.5) / dt)):
            s = min(i * dt / dur, 1.0); k = 10*s**3 - 15*s**4 + 6*s**5
            sim.set_target({j: a[j] + (b[j] - a[j]) * k for j in a})
            sim.step()
        drift, on_seat, feet = sim.health()
        row = []
        for cam in ("group_view", "side_view"):
            r.update_scene(sim.d, camera=cam)
            row.append(r.render())
        tiles.append(_label(np.concatenate(row, 1), f"{p}   drift {drift*100:.1f} cm  seat={'Y' if on_seat else 'N'}"))
    cols = 4
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [np.concatenate(tiles[i:i + cols], 1) for i in range(0, len(tiles), cols)]
    imageio.imwrite(out, np.concatenate(rows, 0))
    print("wrote", out)


def _label(img, text):
    try:
        from PIL import Image, ImageDraw
        im = Image.fromarray(img)
        dr = ImageDraw.Draw(im)
        dr.rectangle([0, 0, img.shape[1], 18], fill=(0, 0, 0))
        dr.text((6, 3), text, fill=(255, 255, 255))
        return np.array(im)
    except ImportError:
        return img


def render_video(tl, out, t_start, t_end, fps=30, w=960, h=540):
    import imageio
    sim = Sim()
    r = mujoco.Renderer(sim.m, h, w)
    dt = sim.m.opt.timestep
    # fast-forward physics to t_start
    for i in range(int(t_start / dt)):
        sim.set_target(tl.target(i * dt))
        sim.step()
    writer = imageio.get_writer(out, fps=fps, quality=7)
    t = t_start
    per_frame = int(round(1 / fps / dt))
    while t < t_end:
        for _ in range(per_frame):
            sim.set_target(tl.target(t))
            sim.step()
            t += dt
        r.update_scene(sim.d, camera="three_quarter")
        a = r.render()
        r.update_scene(sim.d, camera="group_view")
        b = r.render()
        frame = np.concatenate([b[:, w // 4: 3 * w // 4], a[:, w // 4: 3 * w // 4]], 1)
        writer.append_data(_label(frame, f"{tl.section_at(t)[1]}   |   {tl.caption(t)}"))
    writer.close()
    print("wrote", out)


def run_viewer(tl, t_start, speed):
    import mujoco.viewer
    sim = Sim()
    dt = sim.m.opt.timestep
    for i in range(int(t_start / dt)):
        sim.set_target(tl.target(i * dt))
        sim.step()
    t = t_start
    last_cap = None
    with mujoco.viewer.launch_passive(sim.m, sim.d) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        v.cam.fixedcamid = sim.m.camera("three_quarter").id
        wall0, t0 = time.time(), t
        frame = 1 / 30
        while v.is_running() and t < tl.total:
            f0 = time.time()
            target_t = t0 + (f0 - wall0) * speed
            budget = min(target_t, t + frame * speed)   # never more than one frame of sim per repaint
            with v.lock():
                while t < budget:
                    sim.set_target(tl.target(t))
                    sim.step()
                    t += dt
            if target_t - t > 0.5:                      # machine too slow: slow down, don't freeze
                wall0, t0 = time.time(), t
            v.sync()
            cap = tl.caption(t)
            if cap and cap != last_cap:
                print(f"[{int(t//60)}:{int(t%60):02d}] {tl.section_at(t)[1]}: {cap}", flush=True)
                last_cap = cap
            time.sleep(max(0.0, frame - (time.time() - f0)))


def run_live(tl, t_start, speed):
    """Live viewer that works on any GPU: offscreen MuJoCo render shown in an OpenCV window.

    Keys: space pause | 1 group view, 2 side, 3 three-quarter | + / - speed | n next section
          s spoken stop (arms home slowly) | q / Esc quit
    """
    import cv2
    sim = Sim()
    dt = sim.m.opt.timestep
    for i in range(int(t_start / dt)):
        sim.set_target(tl.target(i * dt))
        sim.step()
    W, H = 1280, 720
    r = mujoco.Renderer(sim.m, H, W)
    cams = ["group_view", "side_view", "three_quarter"]
    cam, paused, stopped, t = 2, False, None, t_start
    win = f"CARE chair yoga - Booster {ROBOT.upper()}"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, W, H)
    last = time.time()
    frames = 0
    while t < tl.total:
        now = time.time()
        frames += 1
        if not paused:
            sim_dt = min(now - last, 0.1) * speed
            for _ in range(int(sim_dt / dt)):
                q = tl.target(t) if stopped is None else stopped
                sim.set_target(q)
                sim.step()
                t += dt
        last = now
        r.update_scene(sim.d, camera=cams[cam])
        img = cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR)
        sec = tl.section_at(t)[1]
        cap = "STOPPED: arms home, robot stays seated" if stopped is not None else tl.caption(t)
        cv2.rectangle(img, (0, 0), (W, 70), (20, 20, 20), -1)
        cv2.putText(img, f"{int(t//60)}:{int(t%60):02d}  {sec}   [{speed:g}x{' PAUSED' if paused else ''}]",
                    (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (120, 200, 255), 2, cv2.LINE_AA)
        cv2.putText(img, cap[:110], (14, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (240, 240, 240), 1, cv2.LINE_AA)
        cv2.putText(img, "space pause  1/2/3 camera  +/- speed  n next  s stop  q quit", (14, H - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (170, 170, 170), 1, cv2.LINE_AA)
        cv2.imshow(win, img)
        k = cv2.waitKey(max(1, int(1000 / 30 - (time.time() - now) * 1000))) & 0xFF
        closed = frames > 30 and cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1
        if k in (ord("q"), 27) or closed:
            break
        if k == ord(" "):
            paused = not paused
        elif k in (ord("1"), ord("2"), ord("3")):
            cam = k - ord("1")
        elif k in (ord("+"), ord("=")):
            speed = min(speed * 2, 8)
        elif k == ord("-"):
            speed = max(speed / 2, 0.25)
        elif k == ord("s") and stopped is None:
            stopped = dict(BASE)
        elif k == ord("n"):
            nxt = [s[2] for s in tl.secs if s[2] > t + 0.5]
            if nxt:
                for i in range(int((nxt[0] - t) / dt)):
                    sim.set_target(tl.target(t))
                    sim.step()
                    t += dt
    cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", choices=sorted(scene.ROBOTS), default="k1")
    ap.add_argument("--viewer", action="store_true", help="live OpenCV viewer (works on any GPU)")
    ap.add_argument("--mjviewer", action="store_true", help="native MuJoCo GLFW viewer")
    ap.add_argument("--video")
    ap.add_argument("--poses", action="store_true")
    ap.add_argument("--report", action="store_true")
    ap.add_argument("--section", help="section id to start at (e.g. B4_legs)")
    ap.add_argument("--only", action="store_true", help="with --video: stop at end of that section")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--listen", type=float, default=6.0, help="simulated listening window (s)")
    a = ap.parse_args()
    use_robot(a.robot)
    tl = Timeline(PROTO, a.listen)
    t_start, t_end = 0.0, tl.total
    if a.section:
        ids = [s[0] for s in tl.secs]
        if a.section not in ids:
            sys.exit(f"unknown section; choose from {ids}")
        i = ids.index(a.section)
        t_start = tl.secs[i][2]
        if a.only and i + 1 < len(ids):
            t_end = tl.secs[i + 1][2]
    if a.poses:
        render_poses(str(ROOT / f"sim/renders/poses_{a.robot}.png"))
    elif a.report:
        run_report(tl)
    elif a.video:
        render_video(tl, a.video, t_start, t_end)
    else:
        print("sections:", ", ".join(f"{s[0]}@{int(s[2]//60)}:{int(s[2]%60):02d}" for s in tl.secs))
        if a.mjviewer:
            run_viewer(tl, t_start, a.speed)
        else:
            run_live(tl, t_start, a.speed)


if __name__ == "__main__":
    main()
