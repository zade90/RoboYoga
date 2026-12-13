"""Build the CARE seated scene: official Booster T1 MJCF (third_party/booster_assets) + a chair.

Robot faces +x (toward the group / camera). Robot's left = +y.
"""
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
T1_XML = ROOT / "third_party/booster_assets/robots/T1/T1_23dof.xml"

# Chair sized for T1: shank+foot ~= 0.335 m knee-to-sole, thigh collider radius ~0.055
SEAT_H = 0.285        # top of seat above floor (m)
SEAT_DEPTH = 0.30
SEAT_W = 0.42
BACK_H = 0.38         # backrest height above seat


def build(seat_h: float = SEAT_H):
    spec = mujoco.MjSpec.from_file(str(T1_XML))
    spec.option.timestep = 0.002
    wb = spec.worldbody
    # Official MJCF ships a frictionless floor (condim=1, fine for RL locomotion). A real care-home
    # floor has friction, and seated feet rely on it, so enable tangential friction.
    g = spec.geom("ground")
    g.condim = 3
    g.friction = [0.9, 0.02, 0.01]

    # ---- chair (static) ----
    chair = wb.add_body(name="chair", pos=[-0.05, 0, 0])
    wood = [0.55, 0.38, 0.22, 1]
    chair.add_geom(name="seat", type=mujoco.mjtGeom.mjGEOM_BOX, size=[SEAT_DEPTH / 2, SEAT_W / 2, 0.02],
                   pos=[0, 0, seat_h - 0.02], rgba=wood, friction=[1.2, 0.02, 0.01])
    chair.add_geom(name="backrest", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.015, SEAT_W / 2, BACK_H / 2],
                   pos=[-SEAT_DEPTH / 2 - 0.015, 0, seat_h + BACK_H / 2], rgba=wood)
    for sx in (-1, 1):
        for sy in (-1, 1):
            chair.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.015, 0.015, (seat_h - 0.04) / 2],
                           pos=[sx * (SEAT_DEPTH / 2 - 0.02), sy * (SEAT_W / 2 - 0.02), (seat_h - 0.04) / 2],
                           rgba=wood, contype=0, conaffinity=0)

    # ---- group-side markers: 2.0 m safety line ----
    wb.add_geom(name="safety_line", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.01, 1.5, 0.001],
                pos=[2.0, 0, 0.001], rgba=[0.95, 0.6, 0.1, 1], contype=0, conaffinity=0)

    # ---- cameras ----
    wb.add_camera(name="group_view", pos=[2.3, 0.0, 0.85], xyaxes=[0, 1, 0, -0.33, 0, 0.94])
    wb.add_camera(name="side_view", pos=[0.25, -2.2, 0.75], xyaxes=[1, 0, 0, 0, 0.3, 0.95])
    wb.add_camera(name="three_quarter", pos=[1.6, -1.5, 1.0], xyaxes=[0.68, 0.73, 0, -0.27, 0.25, 0.93])

    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 720
    model = spec.compile()
    return model


def seated_initial_qpos(model, q_joints: dict, seat_h: float = SEAT_H):
    """Place the trunk so the pelvis sits on the seat with thighs horizontal."""
    d = mujoco.MjData(model)
    d.qpos[:] = 0
    d.qpos[3] = 1.0
    for k, v in q_joints.items():
        d.qpos[model.joint(k).qposadr[0]] = v
    # hip pitch axis is 0.1155 below trunk origin; thigh collider bottom ~0.06 below hip axis
    d.qpos[0] = -0.05 - 0.0625 + 0.07     # sit toward the FRONT of the chair, back off the backrest
    d.qpos[2] = seat_h + 0.062 + 0.1155
    return d
