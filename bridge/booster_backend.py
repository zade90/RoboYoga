"""Robot backends for the CARE bridge (seated Booster K1 by default; T1 supported).

SimBackend  - no hardware; stores joint targets and light colours. Use sim/mujoco/care_sim.py for physics.
K1Backend   - Booster K1 through the official Python SDK `boosteros` (pip install boosteros,
              Python >= 3.10, firmware >= 1.7). Every call below exists in boosteros 1.3.1:
                BoosterRobot/K1(), set_mode('damping'|'prepare'|'walk'|'custom'), list_joints(),
                get_joint_states(), set_joints([JointCommand(name, position, kp=, kd=)]),
                get_battery(), get_fall_down_state(), get_imu(), play_sound(AudioData),
                brain.Speech(robot).synthesize(text, speed=), K1.light_manager.set_color().
T1Backend   - Booster T1 through the C++-mirrored binding (see joint_map_t1.json); unverified.

SEATED CONTROL: staff seat the robot while it is in DAMP. connect() sends seated_tall BEFORE
switching to custom mode (boosteros allows sending the target first), so the motors engage
at the pose the robot is already in. Booster's guide says to use a hoist for CUSTOM-mode or
low-level joint code: do the first custom-mode bring-up with the robot seated AND on the hoist.
"""
from __future__ import annotations

import json
import os
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ROBOT = os.getenv("CARE_ROBOT", "k1").lower()
JMAP = json.loads((ROOT / f"motion/joint_map_{ROBOT}.json").read_text())["joints"]


class SimBackend:
    name = "sim"

    def __init__(self):
        self.mode = "custom"
        self.connected = True
        self._q: dict[str, float] = {}
        self.light = None

    def connect(self):
        return True

    def set_mode(self, mode: str):
        self.mode = mode

    def battery_pct(self) -> float:
        return 100.0

    def fallen(self) -> bool:
        return False

    def send_upper_body(self, targets_rad: dict[str, float]):
        """Full seated pose keyed by official MJCF joint names (radians)."""
        self._q.update(targets_rad)

    def read_upper_body(self) -> dict[str, float]:
        return dict(self._q)

    def set_light(self, rgb):
        self.light = tuple(rgb)

    def move(self, vx, vy, vyaw):
        raise RuntimeError("locomotion disabled while seated")

    def say_on_robot(self, text: str, speed: float = 0.9):
        print(f"[sim robot speaker] {text}")


class K1Backend:
    name = "booster-k1"

    def __init__(self, virtual_robot_name: str = ""):
        self.virtual = virtual_robot_name     # Booster Studio simulation target, if any
        self.connected = False
        self.mode = "unknown"
        self._lock = threading.Lock()
        self._last: dict[str, float] = {}
        self._light_on = False

    def connect(self, seated_pose: dict[str, float] | None = None):
        from boosteros.robots.booster import K1
        from boosteros.types import JointCommand
        from boosteros import brain
        self._JointCommand = JointCommand
        self.robot = K1(virtual_robot_name=self.virtual) if self.virtual else K1()
        names = [j.name for j in self.robot.list_joints()]
        expected = sorted(JMAP, key=lambda n: JMAP[n]["sdk_index"])
        if [JMAP[n]["sdk_name"] for n in expected] != names:
            raise RuntimeError(f"robot joint order differs from joint_map_k1.json: {names}")
        self.speech = brain.Speech(self.robot)
        self.mode = self.robot.get_mode()
        self.connected = True
        if seated_pose:
            self.send_upper_body(seated_pose)   # target first, then enter custom mode
            self.set_mode("custom")
        return True

    def set_mode(self, mode: str):
        self.robot.set_mode(mode)               # blocks until confirmed (5 s timeout)
        self.mode = mode

    def battery_pct(self) -> float:
        try:
            b = self.robot.get_battery()
            return float(getattr(b, "soc", getattr(b, "percentage", float("nan"))))
        except Exception:  # noqa: BLE001
            return float("nan")

    def fallen(self) -> bool:
        try:
            s = self.robot.get_fall_down_state()
            return bool(getattr(s, "is_fall_down", getattr(s, "fall_down", False)))
        except Exception:  # noqa: BLE001
            return False

    def send_upper_body(self, targets_rad: dict[str, float]):
        """Stream the FULL 22-joint seated command (name kept for API compatibility)."""
        with self._lock:
            self._last.update(targets_rad)
            cmds = [self._JointCommand(name=JMAP[n]["sdk_name"], position=float(self._last.get(n, 0.0)),
                                       kp=float(JMAP[n]["kp"]), kd=float(JMAP[n]["kd"]))
                    for n in sorted(JMAP, key=lambda n: JMAP[n]["sdk_index"])]
            self.robot.set_joints(cmds)

    def read_upper_body(self) -> dict[str, float]:
        return dict(self._last)

    def set_light(self, rgb):
        lm = self.robot.light_manager
        if not self._light_on:
            lm.enable_custom_control()
            self._light_on = True
        lm.set_color(tuple(int(c) for c in rgb))

    def release_light(self):
        if self._light_on:
            self.robot.light_manager.disable_custom_control()
            self._light_on = False

    def move(self, vx, vy, vyaw):
        raise RuntimeError("locomotion disabled while seated")

    def say_on_robot(self, text: str, speed: float = 0.9):
        """On-robot TTS: boosteros Speech.synthesize -> play_sound (blocks until played)."""
        audio = self.speech.synthesize(text, speed=speed).result()
        self.robot.play_sound(audio).wait(timeout=audio.duration.seconds + 10)


def make_backend():
    kind = os.getenv("CARE_BACKEND", "sim")
    if kind == "sim":
        return SimBackend()
    if ROBOT == "k1":
        return K1Backend(os.getenv("CARE_VIRTUAL_ROBOT", ""))
    raise RuntimeError("Real-robot backend implemented for K1 only; T1 uses the C++ SDK (see README)")
