"""CARE session engine for Booster: walks the protocol JSON. The engine (not the LLM) owns step
order, exercise wording, motion cues, stop and check-in consequences.

LLM acknowledgements (ask/checkpoint/riff) are a hook: plug in the CARE voice session +
stage-direction templates from the Reachy implementation at `acknowledge()`.
"""
from __future__ import annotations

import json
import re
import threading
import time
import uuid
from pathlib import Path


class Engine:
    def __init__(self):
        self.protocol = None
        self.record: dict = {}
        self.section = self.step = None
        self.paused = threading.Event()
        self._cue = threading.Event()
        self._skip = threading.Event()
        self._abort = threading.Event()
        self.pending_flags: list[dict] = []
        self.thread: threading.Thread | None = None

    # ---- control ----
    def start(self, path: Path) -> str:
        self.protocol = json.loads(Path(path).read_text())
        sid = uuid.uuid4().hex[:8]
        self.record = {"session_id": sid, "protocol": self.protocol["protocol_id"], "version": self.protocol["version"],
                       "started": time.time(), "captures": {}, "transcript": [], "flags": [], "motion_log": []}
        self._abort.clear()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        return sid

    def cue(self):
        self._cue.set()

    def skip(self):
        self._skip.set()

    def abort(self, reason: str):
        if self.thread and self.thread.is_alive():
            self._abort.set()
            self.record.setdefault("flags", []).append({"t": time.time(), "type": "stop", "reason": reason,
                                                       "section": self.section, "step": self.step})
            import server
            self._light("stop")
            server.SPEECH.say(self.protocol["fixed_lines"]["stop"])

    def state(self):
        import server
        return {"section": self.section, "step": self.step, "paused": self.paused.is_set(),
                "running": bool(self.thread and self.thread.is_alive()), "motion": server.MOTION.active,
                "pending_flags": self.pending_flags}

    # ---- helpers ----
    def _log(self, role, text):
        self.record["transcript"].append({"t": round(time.time() - self.record["started"], 2), "role": role,
                                          "text": text, "section": self.section, "step": self.step})

    def _wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self._abort.is_set():
                raise _Abort
            while self.paused.is_set() and not self._abort.is_set():
                time.sleep(0.1)
            time.sleep(0.05)

    def _light(self, cue):
        import server
        rgb = self.protocol.get("lights", {}).get(cue)
        if rgb:
            try:
                server.backend.set_light(rgb)
            except Exception:  # noqa: BLE001 - lights are cosmetic, never block the session
                pass

    def _say(self, text, motion=None, light="speaking"):
        import server
        self._light(light)
        text = text.replace("{name_spoken}", "Booster")
        self._log("robot", text)
        res = server.speech_say(server.SayReq(text=text, motion=server.MotionCue(**motion) if motion else None))
        if motion:
            self.record["motion_log"].append({"t": time.time(), "motion": motion, "section": self.section})
        self._wait(max(res["est_duration_s"], res["motion_duration_s"]) + self.protocol["line_gap_s"])

    def _listen(self, field):
        import server
        self._light("listening")
        res = server.speech_listen()
        tr = res.get("transcript", "")
        self._log("group", tr)
        for pat in self.protocol["discomfort_lexicon"]:
            if re.search(pat, tr, re.I):
                self.pending_flags.append({"pattern": pat, "text": tr, "section": self.section})
        self.record["captures"][field] = {"value": tr or "did_not_respond", "raw": tr, "section": self.section}
        return tr

    def acknowledge(self, question, transcript, audience_note=None):
        """HOOK: send CARE stage direction to voice LLM (1-3 sentence ack, no questions)."""
        return None

    # ---- main loop ----
    def _run(self):
        import server
        try:
            for sec in self.protocol["sections"]:
                self.section = sec["id"]
                server.STATE["exercise_block"] = sec["type"] == "static" and "exercise" in sec
                if sec.get("raise_pending_flags_first") and self.pending_flags:
                    self.record["flags"].extend(self.pending_flags)
                    self.pending_flags = []
                    self._say(self.protocol["fixed_lines"]["discomfort_checkin"], {"pose": "listen", "duration_s": 2})
                    self._listen(f"{sec['id']}_checkin_response")
                if sec.get("pre_block_still_s"):
                    self._wait(sec["pre_block_still_s"])
                for i, st in enumerate(sec["steps"]):
                    self.step = i
                    self._skip.clear()
                    t = st["type"]
                    if t == "wait_for_cue":
                        if st.get("motion"):
                            server.run_cue(st["motion"])
                        self._cue.clear()
                        while not self._cue.is_set():
                            self._wait(0.2)
                    elif t in ("say", "return"):
                        if st.get("text"):
                            self._say(st["text"], st.get("motion"), st.get("light") or sec.get("light") or "speaking")
                        elif st.get("motion"):
                            d = server.run_cue(st["motion"])
                            self._wait(d + 0.5)
                    elif t == "hold":
                        if st.get("text"):
                            self._say(st["text"], light=st.get("light", "hold"))
                        self._light(st.get("light", "hold"))
                        self._wait(st["seconds"] / server.STATE["speed_scale"])
                    elif t in ("ask", "checkpoint", "rate", "prompt"):
                        self._say(st["text"], st.get("motion") or {"pose": "listen", "duration_s": 1.5})
                        if self._skip.is_set():
                            self._say(self.protocol["fixed_lines"]["skip"])
                            continue
                        tr = self._listen(st.get("field", f"{sec['id']}_{i}"))
                        if t == "prompt" and not tr:
                            self._say(st["move_on"])
                        else:
                            ack = self.acknowledge(st["text"], tr)
                            if ack:
                                self._say(ack)
                        if st.get("action_after") == "set_speed_scale_from_pace" and re.search(r"too fast|quick", tr, re.I):
                            server.STATE["speed_scale"] = 0.8
                    elif t == "riff":
                        ack = self.acknowledge(st["topic"], "")
                        if ack:
                            self._say(ack)
            server.STATE["exercise_block"] = False
        except _Abort:
            pass
        finally:
            server.STATE["session_lock"] = False
            server.STATE["exercise_block"] = False
            self.record["ended"] = time.time()


class _Abort(Exception):
    pass


ENGINE = Engine()
