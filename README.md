# CARE on Booster T1: Seated Robot-Guided Chair Yoga

This is a port of the CARE chair-yoga protocol from Reachy Mini to the **Booster T1 humanoid**
(23 DoF). The robot **sits on its own chair for the whole session** and does every pose with
the group, using its full body: posture, spine lean from the hips, waist twist, legs, arms and head.
All poses, timing and safety limits are checked in a physics simulation of the **official Booster
T1 model** (`BoosterRobotics/booster_assets`).

The session logic carries over from Reachy CARE: a fixed approved script, typed steps run by an
engine, an LLM that only writes short acknowledgements, a spoken stop, and discomfort check-ins.

```
Booster-CARE/
├── protocol/chair_yoga_session.json     full verbatim session script, each line with its motion cue
├── motion/pose_library_t1_seated.json   seated poses, radians, official T1 joint names (FK-verified)
├── motion/joint_map_t1.json             official limits + SDK index order + CARE seated envelope
├── api/openapi.yaml                     bridge API: speech, motion, session, safety
├── bridge/                              FastAPI bridge + engine + Booster SDK backend
├── sim/mujoco/                          physics simulation on the official T1 model
│   ├── scene.py                         T1 MJCF + chair (seat 0.285 m) + cameras
│   └── care_sim.py                      viewer / video / pose sheet / physics report
├── sim/renders/                         poses.png, exercise_blocks.mp4
└── third_party/                         run ./fetch_third_party.sh (official Booster model + SDK)
```

## Simulation clips

The official Booster T1 model in MuJoCo, seated, running the session script (left: the group's view, right: three-quarter view). Full run: [sim/renders/exercise_blocks.mp4](sim/renders/exercise_blocks.mp4).

<table>
<tr><td align="center"><img src="sim/renders/clips/1_mountain_breath.gif" width="380"><br><b>1. Seated Mountain + Breath Arm Sweep</b> · <a href="sim/renders/clips/1_mountain_breath.mp4">mp4</a></td><td align="center"><img src="sim/renders/clips/1b_neck_turns.gif" width="380"><br><b>1b. Neck turns</b> · <a href="sim/renders/clips/1b_neck_turns.mp4">mp4</a></td></tr>
<tr><td align="center"><img src="sim/renders/clips/2_cat_cow.gif" width="380"><br><b>2. Seated Cat–Cow</b> · <a href="sim/renders/clips/2_cat_cow.mp4">mp4</a></td><td align="center"><img src="sim/renders/clips/3_twist.gif" width="380"><br><b>3. Gentle Seated Twist</b> · <a href="sim/renders/clips/3_twist.mp4">mp4</a></td></tr>
<tr><td align="center"><img src="sim/renders/clips/4a_march.gif" width="380"><br><b>4a. Seated March</b> · <a href="sim/renders/clips/4a_march.mp4">mp4</a></td><td align="center"><img src="sim/renders/clips/4b_leg_extension.gif" width="380"><br><b>4b. Leg Extension</b> · <a href="sim/renders/clips/4b_leg_extension.mp4">mp4</a></td></tr>
<tr><td align="center"><img src="sim/renders/clips/5_warrior2.gif" width="380"><br><b>5. Seated Warrior II</b> · <a href="sim/renders/clips/5_warrior2.mp4">mp4</a></td></tr>
</table>

## Run the simulation

```bash
./fetch_third_party.sh
pip install mujoco imageio imageio-ffmpeg pillow
cd sim/mujoco
python care_sim.py --viewer                          # interactive 3D, full session, real time
python care_sim.py --viewer --section B4_legs        # jump to a block
python care_sim.py --video out.mp4 --section B2_cat_cow --only
python care_sim.py --poses                           # contact sheet of every pose
python care_sim.py --report                          # slide / tracking / torque report
```

Physics: the official `T1_23dof.xml` model, a free-floating trunk sitting on a chair with real
contacts, and joint PD control clipped to the official actuator torque limits (the same scheme as
low-level `kCustom` mode on the robot). Movements are min-jerk and slowed so no joint exceeds the
CARE speed caps.

**Why MuJoCo rather than Isaac Sim:** this machine has no NVIDIA GPU, and Isaac Sim needs an
RTX GPU. The same official URDF (`T1_23dof.urdf`) loads into Isaac Sim/Isaac Lab
(`BoosterRobotics/booster_train`) on a GPU machine, and the pose library uses the same joint
names in both.

## The five exercises (seated, robot mirrors the group)

| # | Exercise | What Booster does (official joints) |
|---|---|---|
| 1 | **Seated Mountain + Breath Arm Sweep** (+ neck turns) | Sits tall, arms sweep overhead (shoulder_pitch −2.75, roll ±1.3) on a 4 s inhale and 6 s exhale; head yaw ±0.6 |
| 2 | **Seated Cat–Cow** | Cow: trunk tilts forward from the hips (hip_pitch −1.75), chest open, gaze up. Cat: trunk back (−1.45), chin down, arms forward as if hugging a ball |
| 3 | **Gentle Seated Twist** | waist_yaw ±0.45 + head ±0.35; one hand to the opposite knee, the other back toward the chair |
| 4 | **Seated March + Leg Extension** | Hands hold the seat; thigh lifts (hip_pitch −1.72); knee straightens partway (knee 1.0) with toes up |
| 5 | **Seated Warrior II** | Front knee opens (hip_roll 0.35), arms out at shoulder height, gaze over the front hand |

They are framed by a posture setup ("scoot forward, feet flat hip-width, knees over ankles, sit
tall, shoulders down"), which is also the **home position** the robot returns to after every move.
After that come guided relaxation, three check-ins and the closing interview.

## Simulation results (official T1 model, whole session ≈ 14 min plus live conversation)

* The robot **stays seated for the whole session**: it never loses contact with the seat.
* Peak torque is **≤ 39 % of the official limit** on every joint (shoulder pitch during arm sweeps).
* **Open issue: the leg block makes the robot creep on the chair.** The pelvis slides ≈ 3 cm and
  rotates ≈ 6° over the march and extension. Lifting a leg loads one sitting bone, and holding up
  the ≈ 4 kg leg twists the pelvis around the planted foot. This is the same in all speed and
  friction tests. More compliant legs make it worse: in one test the robot slid right off.
  Lift heights are already reduced. **Before running it with people:** use a non-slip seat pad
  and measure the pelvis yaw on the robot (IMU) across the leg block. If it creeps, keep only the
  march, or drop block 4.
* Problems the sim caught that were fixed: arms "overhead" came out as a T-pose; cat and namaste
  arms pointed the wrong way (re-solved with forward kinematics); abrupt pose changes threw the
  robot off the chair (all motion is now ramped); the official floor has no friction
  (`condim=1`), which hid foot sliding.

## Safety envelope (seated)

| Rule | Value | Enforced by |
|---|---|---|
| Robot never stands or walks | Knee ≥ 0.9 rad, hip pitch ∈ [−1.95, −1.35]; locomotion endpoint always 409 | bridge envelope (`joint_map_t1.json`) |
| Distance to the first row | ≥ 2.0 m (orange line in sim) | setup checklist |
| Speed caps (rad/s) | head/waist 0.35, shoulder 0.55, elbow 0.6, hip 0.3, knee/ankle 0.5 | min-jerk duration stretch |
| Spoken / key stop | Speech cut, motion cancelled, slow return to `seated_tall` at ≤ 0.3 rad/s. **Never damping** | `/safety/stop` |
| Hardware e-stop | Facilitator holds the remote. Damping = limp, but the robot is seated, so it slumps in the chair rather than falling from standing | Booster remote |

## Robot control (from the official SDK)

* Staff seat the robot while it is in damping. Then the bridge switches to `RobotMode.kCustom`
  and immediately streams `seated_tall`.
* `LowCmd` carries 23 `MotorCmd` entries `{q, dq, tau, kp, kd}` in `JointIndex` order, with
  `cmd_type SERIAL` so that indices 15/16 and 21/22 are ankle pitch/roll. Without SERIAL, those
  indices are the real robot's parallel ankle cranks.
* Seated gains validated in sim: hips/knees/waist 220/11, ankles 80/4, arms 60/3, head 15/0.75.
* Robot speaker: `AiClient.StartTts` / `SendTtsText`. Default speech is a room speaker on the laptop.
* The SDK release is C++. The Python backend mirrors it one-to-one, and the lines marked
  VERIFY must be checked against the Python binding installed on the robot.

## Before any participant session

1. Run `python care_sim.py --report` after every script or pose change.
2. On the robot, with no one within 3 m: seat it, enter custom mode at 50 % speed, and run each
   block alone while the facilitator holds the e-stop.
3. Measure pelvis creep during block 4 (see the open issue above).
4. Check the actual chair: armless, rigid, non-slip pad, seat height about 0.285 m (knees at
   about 90° with feet flat).
