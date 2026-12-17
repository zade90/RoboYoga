"""CARE Booster bridge (see api/openapi.yaml).

Run (simulation, no robot):   uvicorn server:app --port 8080
Run (robot):                  CARE_BACKEND=booster ROBOT_IP=192.168.10.102 uvicorn server:app --port 8080
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from pathlib import Path

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel

from booster_backend import ROBOT, make_backend

ROOT = Path(__file__).resolve().parent.parent
JOINT_MAP = json.loads((ROOT / f"motion/joint_map_{ROBOT}.json").read_text())
LIB = json.loads((ROOT / f"motion/pose_library_{ROBOT}_seated.json").read_text())
LIB.setdefault("sequences", {})
JOINTS = JOINT_MAP["joints"]
STOP_VEL = 0.3  # rad/s, arms/legs return to seated_tall on stop
VCAP = LIB["care_velocity_limits_rad_s"]


def vcap(name):
    return next((v for k, v in VCAP.items() if k in name), 0.4)
MIN_BATTERY = 40.0

backend = make_backend()
backend.connect(LIB["poses"]["seated_tall"]) if backend.name != "sim" else backend.connect()

app = FastAPI(title="CARE Booster Bridge", version="0.1.0")
STATE = {"session_lock": False, "exercise_block": False, "speed_scale": 1.0}


_K1_NAMES = {"left_shoulder_pitch_joint": "aaleft_shoulder_pitch_joint",
             "right_shoulder_pitch_joint": "aaright_shoulder_pitch_joint"}


def _adapt(p: dict) -> dict:
    """Protocol inline poses use T1 joint names; translate for K1 (no waist joint)."""
    if ROBOT != "k1":
        return dict(p)
    return {_K1_NAMES.get(k, k): v for k, v in p.items() if k != "waist_yaw_joint"}


# ======================= MOTION =======================
class Motion:
    """Speed-clamped, envelope-limited min-jerk trajectories (radians, official T1 joint names, seated)."""

    def __init__(self):
        self.q = dict(LIB["poses"]["seated_tall"])
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None
        self.active: str | None = None

    # -- pose resolution --
    def resolve(self, pose=None, joints=None, mirror=True) -> dict[str, float]:
        if pose is not None:
            if isinstance(pose, dict):
                tgt = {**LIB["poses"]["seated_tall"], **_adapt(pose)}
            elif pose in LIB["poses"]:
                tgt = {**LIB["poses"]["seated_tall"], **LIB["poses"][pose]}
            else:
                raise HTTPException(422, f"unknown pose '{pose}'")
        else:
            tgt = {}
        tgt.update(_adapt(joints or {}))
        # Library poses are authored mirrored (robot faces the group); mirror=False is not supported.
        for k, v in tgt.items():
            if k not in JOINTS:
                raise HTTPException(422, f"unknown joint '{k}'")
            lim = JOINTS[k]
            if not lim["care_min"] <= v <= lim["care_max"]:
                raise HTTPException(422, f"{k}={v} outside CARE seated envelope [{lim['care_min']},{lim['care_max']}]")
        return tgt

    def safe_duration(self, tgt, requested, vel_cap=None) -> float:
        # min-jerk peak velocity = 1.875 * average velocity
        need = 0.0
        for k, v in tgt.items():
            cap = vel_cap or vcap(k)
            need = max(need, 1.875 * abs(v - self.q[k]) / cap)
        return max(requested / STATE["speed_scale"], need, 0.3)

    # -- execution --
    def go(self, tgt: dict, duration: float, label: str, blocking=False, vel_cap=None):
        self.cancel()
        dur = self.safe_duration(tgt, duration, vel_cap)
        self._cancel.clear()
        self.active = label
        t = threading.Thread(target=self._run, args=(dict(self.q), tgt, dur), daemon=True)
        self._thread = t
        t.start()
        if blocking:
            t.join()
        return dur

    def _run(self, start, tgt, dur):
        t0 = time.monotonic()
        while not self._cancel.is_set():
            s = min((time.monotonic() - t0) / dur, 1.0)
            a = 10 * s**3 - 15 * s**4 + 6 * s**5  # min-jerk
            for k, v in tgt.items():
                self.q[k] = start[k] + (v - start[k]) * a
            backend.send_upper_body(self._to_t1())
            if s >= 1.0:
                break
            time.sleep(0.02)
        self.active = None

    def _to_t1(self):
        return dict(self.q)

    def cancel(self):
        self._cancel.set()
        if self._thread and self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=0.2)

    def play_steps(self, steps, repeat=1, blocking=False, mirror=True):
        def run():
            for _ in range(repeat):
                for st in steps:
                    if self._cancel_seq.is_set():
                        return
                    self.go(self.resolve(st["pose"], mirror=mirror), st["duration_s"], "seq", blocking=True)
                    if st.get("hold_s"):
                        time.sleep(st["hold_s"] / STATE["speed_scale"])
        self._cancel_seq = threading.Event()
        th = threading.Thread(target=run, daemon=True)
        th.start()
        if blocking:
            th.join()

    _cancel_seq = threading.Event()

    def stop_all(self):
        self._cancel_seq.set()
        self.cancel()


MOTION = Motion()


# ======================= SPEECH =======================
class Speech:
    def __init__(self):
        self._lock = threading.Lock()
        self.speaking = False

    @staticmethod
    def estimate(text, rate=0.9):
        return len(text.split()) / (2.4 * rate) + 0.3  # ~145 wpm at rate 1.0

    def say(self, text, output="room", rate=0.9, blocking=False):
        def run():
            with self._lock:
                self.speaking = True
                try:
                    if output == "robot":
                        backend.say_on_robot(text)
                        time.sleep(self.estimate(text, rate))
                    else:
                        try:
                            import pyttsx3
                            eng = pyttsx3.init()
                            eng.setProperty("rate", int(175 * rate))
                            eng.say(text)
                            eng.runAndWait()
                        except Exception:  # noqa: BLE001 - no audio device etc.
                            print(f"[say] {text}")
                            time.sleep(self.estimate(text, rate))
                finally:
                    self.speaking = False
        th = threading.Thread(target=run, daemon=True)
        th.start()
        if blocking:
            th.join()
        return self.estimate(text, rate)

    def stop(self):
        # pyttsx3 cannot be interrupted cross-thread reliably; real CARE speech service supports cancel.
        self.speaking = False


SPEECH = Speech()


# ======================= MODELS =======================
class MotionCue(BaseModel):
    pose: str | dict | None = None
    sequence: str | None = None
    gesture: str | None = None
    duration_s: float = 3.0
    hold_s: float = 0.0
    sync: str = "immediate"


class SayReq(BaseModel):
    text: str
    output: str = "room"
    rate: float = 0.9
    blocking: bool = False
    motion: MotionCue | None = None


class PoseReq(BaseModel):
    pose: str | dict | None = None
    joints: dict[str, float] | None = None
    duration_s: float = 3.0
    mirror: bool = True
    blocking: bool = False


class SeqReq(BaseModel):
    name: str
    repeat: int = 1
    speed_scale: float = 1.0


class ModeReq(BaseModel):
    mode: str
    confirm: bool = False


class MoveReq(BaseModel):
    vx: float = 0
    vy: float = 0
    vyaw: float = 0


class StopReq(BaseModel):
    reason: str = "unspecified"


class EStopReq(BaseModel):
    confirm: bool


# ======================= ROUTES =======================
@app.get("/health")
def health():
    batt = backend.battery_pct()
    ok_batt = math.isnan(batt) or batt >= MIN_BATTERY
    return {
        "backend": backend.name, "connected": backend.connected, "robot_mode": backend.mode,
        "battery_pct": None if math.isnan(batt) else batt,
        "session_ready": backend.connected and ok_batt and backend.mode == "custom",
        "session_lock": STATE["session_lock"],
        "robot": ROBOT,
        "fallen": backend.fallen(),
    }


@app.post("/robot/mode")
def robot_mode(r: ModeReq):
    if r.mode == "damping" and (not r.confirm or STATE["session_lock"]):
        raise HTTPException(409, "damping requires confirm=true and no running session (use /safety/estop in emergencies)")
    backend.set_mode(r.mode)
    return {"mode": r.mode}


def run_cue(cue: MotionCue | dict | None, speech_s: float = 0.0):
    if not cue:
        return 0.0
    cue = cue if isinstance(cue, MotionCue) else MotionCue(**cue)
    if cue.gesture:
        if STATE["exercise_block"]:
            return 0.0
        MOTION.play_steps(LIB["gestures"][cue.gesture]["steps"])
        return 0.0
    if cue.sequence:
        MOTION.play_steps(LIB["sequences"][cue.sequence]["steps"])
        return sum(s["duration_s"] + s.get("hold_s", 0) for s in LIB["sequences"][cue.sequence]["steps"])
    dur = max(cue.duration_s, speech_s) if cue.sync == "with_speech" else cue.duration_s
    return MOTION.go(MOTION.resolve(cue.pose), dur, cue.pose)


@app.post("/speech/say")
def speech_say(r: SayReq):
    est = Speech.estimate(r.text, r.rate)
    motion_s = 0.0
    if r.motion and r.motion.sync != "after_speech":
        motion_s = run_cue(r.motion, est)
    SPEECH.say(r.text, r.output, r.rate, blocking=r.blocking)
    if r.motion and r.motion.sync == "after_speech":
        threading.Timer(est, run_cue, args=(r.motion,)).start()
    return {"utterance_id": f"u{int(time.time()*1000)}", "est_duration_s": est, "motion_duration_s": motion_s}


@app.post("/speech/stop")
def speech_stop():
    SPEECH.stop()
    return {"ok": True}


@app.post("/speech/listen")
def speech_listen():
    # Plug the CARE listen-only STT session here. Sim: returns immediately with empty transcript.
    return {"transcript": "", "closed_by": "silence", "discomfort_flags": [], "note": "stub - connect CARE STT"}


@app.get("/motion/poses")
def motion_poses():
    return {k: list(LIB.get(k, {}).keys()) for k in ("poses", "sequences", "gestures")}


@app.post("/motion/pose")
def motion_pose(r: PoseReq):
    tgt = MOTION.resolve(r.pose, r.joints, r.mirror)
    dur = MOTION.go(tgt, r.duration_s, r.pose or "joints", blocking=r.blocking)
    return {"duration_s": round(dur, 2), "targets": tgt}


@app.post("/motion/sequence")
def motion_sequence(r: SeqReq):
    if r.name not in LIB["sequences"]:
        raise HTTPException(422, "unknown sequence")
    STATE["speed_scale"] = max(0.5, min(1.0, r.speed_scale))
    MOTION.play_steps(LIB["sequences"][r.name]["steps"], repeat=min(r.repeat, 4))
    return {"ok": True}


@app.post("/motion/gesture")
def motion_gesture(name: dict):
    g = name.get("name")
    if STATE["exercise_block"]:
        raise HTTPException(409, "gestures disabled inside exercise blocks")
    if g not in LIB["gestures"]:
        raise HTTPException(422, "unknown gesture")
    MOTION.play_steps(LIB["gestures"][g]["steps"])
    return {"ok": True}


@app.get("/motion/state")
def motion_state():
    return {"joints_rad": {k: round(v, 3) for k, v in MOTION.q.items()}, "active": MOTION.active}


@app.post("/locomotion/move")
def locomotion_move(r: MoveReq):
    raise HTTPException(409, "locomotion disabled: CARE runs with the robot seated")
    backend.move(max(-0.2, min(0.2, r.vx)), max(-0.1, min(0.1, r.vy)), max(-0.3, min(0.3, r.vyaw)))
    return {"ok": True}


@app.post("/safety/stop")
def safety_stop(r: StopReq):
    """Soft stop: robot stays seated and returns slowly to seated_tall. Never damping."""
    from engine import ENGINE  # late import to avoid cycle
    ENGINE.abort(r.reason)
    SPEECH.stop()
    MOTION.stop_all()
    MOTION.go(MOTION.resolve("seated_tall"), 4.0, "safe_stop", vel_cap=STOP_VEL)
    STATE["session_lock"] = False
    return {"ok": True, "reason": r.reason}


@app.post("/safety/estop")
def safety_estop(r: EStopReq):
    if not r.confirm:
        raise HTTPException(409, "confirm=true required; robot will go limp and may fall")
    MOTION.stop_all()
    backend.set_mode("damping")
    STATE["session_lock"] = False
    return {"ok": True, "mode": "damping"}


# ---- session routes (engine.py) ----
from engine import ENGINE  # noqa: E402


@app.post("/session/start")
def session_start(body: dict | None = None):
    body = body or {}
    if not health()["session_ready"]:
        raise HTTPException(409, "robot not ready (connection, battery, or mode)")
    STATE["speed_scale"] = float(body.get("speed_scale", 1.0))
    STATE["session_lock"] = True
    sid = ENGINE.start(ROOT / body.get("protocol", "protocol/chair_yoga_session.json"))
    return {"session_id": sid}


@app.post("/session/cue")
def session_cue():
    ENGINE.cue()
    return {"ok": True}


@app.post("/session/skip")
def session_skip():
    ENGINE.skip()
    return {"ok": True}


@app.post("/session/pause")
def session_pause():
    ENGINE.paused.set()
    return {"ok": True}


@app.post("/session/resume")
def session_resume():
    ENGINE.paused.clear()
    return {"ok": True}


@app.get("/session/state")
def session_state():
    return ENGINE.state()


@app.get("/session/record")
def session_record():
    return ENGINE.record


@app.post("/light")
def light(body: dict):
    """Set all robot LEDs: {"rgb": [r,g,b]} or {"cue": "inhale"} (cues from the protocol's lights table)."""
    from engine import ENGINE
    lights = (ENGINE.protocol or json.loads((ROOT / "protocol/chair_yoga_session.json").read_text(encoding="utf-8")))["lights"]
    rgb = body.get("rgb") or lights.get(body.get("cue", ""))
    if not rgb:
        raise HTTPException(422, "give rgb or a known cue")
    backend.set_light(rgb)
    return {"rgb": rgb}
