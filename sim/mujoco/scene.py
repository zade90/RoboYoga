"""Build the CARE seated scene: an official Booster MJCF (third_party/booster_assets) + a chair.

Robot faces +x (toward the group / camera). Robot's left = +y.
The chair height is computed from the robot's own leg geometry, so the robot sits with thighs
horizontal, knees at 90 degrees and soles flat on the floor.
"""
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "third_party/booster_assets/robots"

ROBOTS = {
    "k1": {"xml": ASSETS / "K1/K1_22dof.xml", "pose_lib": "motion/pose_library_k1_seated.json",
           "cam_scale": 0.8},
    "t1": {"xml": ASSETS / "T1/T1_23dof.xml", "pose_lib": "motion/pose_library_t1_seated.json",
           "cam_scale": 1.0},
}

LAST_CAL: dict = {}
SEAT_DEPTH = 0.30
BACK_H = 0.36
SEATED = {"left_hip_pitch_joint": -1.57, "right_hip_pitch_joint": -1.57,
          "left_knee_pitch_joint": 1.57, "right_knee_pitch_joint": 1.57}


def _collision_zmin(m, d, body_filter):
    """Lowest world z over collision geoms whose body name passes body_filter."""
    zmin, xs = np.inf, []
    for g in range(m.ngeom):
        if m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
            continue
        b = m.body(m.geom_bodyid[g]).name
        if not body_filter(b):
            continue
        c, h = m.geom_aabb[g][:3], m.geom_aabb[g][3:]
        R, p = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    w = p + R @ (c + h * np.array([sx, sy, sz]))
                    if w[2] < zmin:
                        zmin = w[2]
                    xs.append(w[0])
    return zmin, (min(xs), max(xs))


def calibrate(robot):
    """Seat height, trunk height above floor, and seat x so the robot sits correctly."""
    m = mujoco.MjModel.from_xml_path(str(ROBOTS[robot]["xml"]))
    d = mujoco.MjData(m)
    d.qpos[:] = 0
    d.qpos[2], d.qpos[3] = 1.0, 1.0
    for k, v in SEATED.items():
        d.qpos[m.joint(k).qposadr[0]] = v
    mujoco.mj_forward(m, d)
    sole, _ = _collision_zmin(m, d, lambda b: "ankle" in b)
    seat_contact, seat_x = _collision_zmin(
        m, d, lambda b: b in ("trunk", "waist_yaw_link") or "hip_pitch" in b or "hip_roll" in b)
    trunk_z = 1.0 - sole + 0.002                    # soles just touch the floor
    seat_h = seat_contact - sole                    # top of seat under the pelvis/hip colliders
    return {"seat_h": round(seat_h, 3), "trunk_z": round(trunk_z, 3),
            "pelvis_x": (seat_x[0] + seat_x[1]) / 2}


def build(robot="k1"):
    cal = calibrate(robot)
    spec = mujoco.MjSpec.from_file(str(ROBOTS[robot]["xml"]))
    spec.option.timestep = 0.002
    wb = spec.worldbody
    # Official MJCFs ship a frictionless floor (condim=1, fine for RL locomotion). A real care-home
    # floor has friction, and seated feet rely on it.
    g = spec.geom("ground")
    g.condim = 3
    g.friction = [0.9, 0.02, 0.01]

    seat_h, seat_w = cal["seat_h"], 0.34 if robot == "k1" else 0.42
    cx = cal["pelvis_x"] - 0.04                      # seat centre slightly behind pelvis: sit forward
    chair = wb.add_body(name="chair", pos=[cx, 0, 0])
    wood = [0.55, 0.38, 0.22, 1]
    chair.add_geom(name="seat", type=mujoco.mjtGeom.mjGEOM_BOX, size=[SEAT_DEPTH / 2, seat_w / 2, 0.02],
                   pos=[0, 0, seat_h - 0.02], rgba=wood, friction=[1.2, 0.02, 0.01])
    chair.add_geom(name="backrest", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.015, seat_w / 2, BACK_H / 2],
                   pos=[-SEAT_DEPTH / 2 - 0.015, 0, seat_h + BACK_H / 2], rgba=wood)
    for sx in (-1, 1):
        for sy in (-1, 1):
            chair.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.015, 0.015, (seat_h - 0.04) / 2],
                           pos=[sx * (SEAT_DEPTH / 2 - 0.02), sy * (seat_w / 2 - 0.02), (seat_h - 0.04) / 2],
                           rgba=wood, contype=0, conaffinity=0)
    wb.add_geom(name="safety_line", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.01, 1.5, 0.001],
                pos=[2.0, 0, 0.001], rgba=[0.95, 0.6, 0.1, 1], contype=0, conaffinity=0)

    s = ROBOTS[robot]["cam_scale"]
    wb.add_camera(name="group_view", pos=[2.3 * s, 0.0, 0.85 * s], xyaxes=[0, 1, 0, -0.33, 0, 0.94])
    wb.add_camera(name="side_view", pos=[0.25, -2.2 * s, 0.75 * s], xyaxes=[1, 0, 0, 0, 0.3, 0.95])
    wb.add_camera(name="three_quarter", pos=[1.6 * s, -1.5 * s, 1.0 * s], xyaxes=[0.68, 0.73, 0, -0.27, 0.25, 0.93])
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 720
    model = spec.compile()
    LAST_CAL.update(cal)
    return model


def seated_initial_qpos(model, q_joints: dict):
    d = mujoco.MjData(model)
    d.qpos[:] = 0
    d.qpos[3] = 1.0
    for k, v in q_joints.items():
        d.qpos[model.joint(k).qposadr[0]] = v
    d.qpos[2] = LAST_CAL["trunk_z"] + 0.01
    return d
