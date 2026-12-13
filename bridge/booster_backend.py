"""Robot backends for the CARE bridge (seated Booster T1).

SimBackend     - no hardware; stores joint targets. Pair with sim/mujoco/care_sim.py for physics.
BoosterBackend - Booster T1 via the Python binding of the Booster Robotics SDK.

Grounded in third_party/booster_robotics_sdk (C++ headers + example/low_level/b1_low_sdk_example.cpp):
  * JointIndex order 0..22 (head, L arm, R arm, waist, L leg, R leg)
  * RobotMode: kDamping=0 (robot goes limp), kPrepare=1, kWalking=2, kCustom=3
  * Low-level commands on topic kTopicJointCtrl, LowCmd with 23 MotorCmd {q, dq, tau, kp, kd}
  * AI client: StartTts / SendTtsText / StopTts (robot speaker)
That SDK release is C++ only. The Python names below (module booster_robotics_sdk_python) follow
the C++ API one-to-one and are marked VERIFY: check them against the binding installed on the robot.

SEATED CONTROL: CARE puts the robot in kCustom while it is already seated (staff seat it in
damping, then switch to custom with the seated pose as the first command). The bridge streams
the whole 23-joint seated pose at 50 Hz with the MuJoCo-validated gains below.
"""
from __future__ import annotations

import json
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
JMAP = json.loads((ROOT / "motion/joint_map_t1.json").read_text())["joints"]
ORDER = sorted(JMAP, key=lambda n: JMAP[n]["sdk_index"])


def gains(name):
    if "aahead" in name:
        return 15.0, 0.75
    if "ankle" in name:
        return 80.0, 4.0
    if any(s in name for s in ("hip", "knee", "waist")):
        return 220.0, 11.0
    return 60.0, 3.0


class SimBackend:
    name = "sim"

    def __init__(self):
        self.mode = "custom"
        self.connected = True
        self._q: dict[str, float] = {}

    def connect(self):
        return True

    def set_mode(self, mode: str):
        self.mode = mode

    def battery_pct(self) -> float:
        return 100.0

    def send_upper_body(self, targets_rad: dict[str, float]):
        """Full seated pose keyed by official T1 joint names (radians)."""
        self._q.update(targets_rad)

    def read_upper_body(self) -> dict[str, float]:
        return dict(self._q)

    def move(self, vx, vy, vyaw):
        raise RuntimeError("locomotion disabled while seated")

    def say_on_robot(self, text: str):
        print(f"[sim robot speaker] {text}")


class BoosterBackend:
    name = "booster"

    def __init__(self, robot_ip: str = "192.168.10.102", net_iface: str | None = None):
        self.robot_ip = robot_ip
        self.net_iface = net_iface
        self.connected = False
        self.mode = "unknown"
        self._lock = threading.Lock()
        self._last: dict[str, float] = {}

    def connect(self):
        import booster_robotics_sdk_python as sdk  # VERIFY module name
        self.sdk = sdk
        sdk.ChannelFactory.Instance().Init(0, self.net_iface or self.robot_ip)
        self.loco = sdk.B1LocoClient()
        self.loco.Init()
        self.low_pub = sdk.B1LowCmdPublisher()  # VERIFY: publisher on kTopicJointCtrl
        self.low_pub.InitChannel()
        self.connected = True
        return True

    def set_mode(self, mode: str):
        m = {"damping": self.sdk.RobotMode.kDamping, "prepare": self.sdk.RobotMode.kPrepare,
             "custom": self.sdk.RobotMode.kCustom}[mode]
        self.loco.ChangeMode(m)
        self.mode = mode

    def battery_pct(self) -> float:
        return float("nan")  # VERIFY: see example/low_level/battery_state_subscriber.cpp

    def send_upper_body(self, targets_rad: dict[str, float]):
        """Stream the FULL 23-joint seated command (name kept for API compatibility)."""
        sdk = self.sdk
        with self._lock:
            self._last.update(targets_rad)
            cmd = sdk.LowCmd()
            cmd.cmd_type = sdk.LowCmdType.SERIAL  # VERIFY: SERIAL => idx 15/16, 21/22 are ankle pitch/roll
            motors = []
            for n in ORDER:
                mc = sdk.MotorCmd()
                kp, kd = gains(n)
                mc.q = self._last.get(n, 0.0)
                mc.dq, mc.tau, mc.kp, mc.kd = 0.0, 0.0, kp, kd
                motors.append(mc)
            cmd.motor_cmd = motors
            self.low_pub.Write(cmd)

    def read_upper_body(self) -> dict[str, float]:
        return dict(self._last)

    def move(self, vx, vy, vyaw):
        raise RuntimeError("locomotion disabled while seated")

    def say_on_robot(self, text: str):
        try:
            if not getattr(self, "ai", None):
                self.ai = self.sdk.AiClient()  # VERIFY
                self.ai.Init()
                self.ai.StartTts(self.sdk.LuiTtsConfig("default"))
            self.ai.SendTtsText(self.sdk.LuiTtsParameter(text))
        except Exception as e:  # noqa: BLE001
            print("[booster] onboard TTS unavailable:", e)
