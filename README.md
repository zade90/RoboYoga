# RoboYoga: CARE seated chair yoga on the Booster K1

A **Booster K1** humanoid (22 DoF, about 20 kg) sits on its own small chair and leads a group
chair-yoga session for older adults and caregivers. It does every pose with the group, mirrors
their sides, cues the breath with its LEDs, and runs a fixed, approved script with short spoken
acknowledgements, check-ins and a spoken stop. The protocol is ported from CARE on Reachy Mini.

Everything is checked in a physics simulation of the **official Booster model**
(`BoosterRobotics/booster_assets`). The same code also runs on the **T1** (`--robot t1`).

## Simulation clips (K1)

The official Booster K1 model in MuJoCo, seated, running the session script (left: the group's view, right: three-quarter view).

<table>
<tr><td align="center"><img src="sim/renders/clips_k1/1_mountain_breath.gif" width="380"><br><b>1. Seated Mountain + Breath Arm Sweep</b> · <a href="sim/renders/clips_k1/1_mountain_breath.mp4">mp4</a></td><td align="center"><img src="sim/renders/clips_k1/1b_neck_turns.gif" width="380"><br><b>1b. Neck turns</b> · <a href="sim/renders/clips_k1/1b_neck_turns.mp4">mp4</a></td></tr>
<tr><td align="center"><img src="sim/renders/clips_k1/2_cat_cow.gif" width="380"><br><b>2. Seated Cat–Cow</b> · <a href="sim/renders/clips_k1/2_cat_cow.mp4">mp4</a></td><td align="center"><img src="sim/renders/clips_k1/3_twist.gif" width="380"><br><b>3. Seated Twist (hip-roll, no waist)</b> · <a href="sim/renders/clips_k1/3_twist.mp4">mp4</a></td></tr>
<tr><td align="center"><img src="sim/renders/clips_k1/4a_march.gif" width="380"><br><b>4a. Seated March</b> · <a href="sim/renders/clips_k1/4a_march.mp4">mp4</a></td><td align="center"><img src="sim/renders/clips_k1/4b_leg_extension.gif" width="380"><br><b>4b. Leg Extension</b> · <a href="sim/renders/clips_k1/4b_leg_extension.mp4">mp4</a></td></tr>
<tr><td align="center"><img src="sim/renders/clips_k1/5_warrior2.gif" width="380"><br><b>5. Seated Warrior II</b> · <a href="sim/renders/clips_k1/5_warrior2.mp4">mp4</a></td></tr>
</table>

T1 clips: [sim/renders/clips_t1](sim/renders/clips_t1) · full runs:
[exercise_blocks_k1.mp4](sim/renders/exercise_blocks_k1.mp4) ·
[exercise_blocks_t1.mp4](sim/renders/exercise_blocks_t1.mp4)

## Repository

```
protocol/chair_yoga_session.json     verbatim session script: motion cue + LED cue on each line
motion/pose_library_k1_seated.json   K1 seated poses (radians, official joint names, FK-verified)
motion/joint_map_k1.json             K1 limits, boosteros SDK names/order, kp/kd, seated envelope
motion/*_t1*                          the same for the T1
api/openapi.yaml                     bridge API: speech, motion, lights, session, safety
bridge/                              FastAPI bridge + engine + boosteros K1 backend
sim/mujoco/                          physics simulation (care_sim.py, make_clips.py, scene.py)
fetch_third_party.sh                 downloads the official Booster models + C++ SDK
```

## Run the simulation

```bash
./fetch_third_party.sh
pip install mujoco imageio imageio-ffmpeg pillow
cd sim/mujoco
python care_sim.py --viewer                          # K1, live viewer, full session (works on any GPU)
python care_sim.py --mjviewer                        # native MuJoCo window (needs a working OpenGL window)
python care_sim.py --viewer --section B4_legs        # jump to a block
python care_sim.py --report                          # slide / tracking / torque report
python care_sim.py --poses                           # contact sheet -> sim/renders/poses_k1.png
python care_sim.py --robot t1 --viewer               # same session on the T1
python make_clips.py --robot k1                      # re-render video + clips
```

**Live viewer keys:** space pause · 1/2/3 camera · +/- speed · n next section · s simulate a spoken stop · q quit.
The live viewer renders off-screen and shows frames in an OpenCV window. On some AMD switchable-graphics laptops the native GLFW viewer only shows a black window, so `--viewer` avoids it.

How the physics works: the official `K1_22dof.xml` with a free-floating trunk on a chair with
real contacts, and joint PD control clipped to the official torque limits. The K1 gains are the
ones in the boosteros `joint_control_example.py`. The chair height comes from the robot's own leg
geometry: **K1 0.238 m**, T1 0.289 m. Isaac Sim needs an NVIDIA RTX GPU. The same official URDF
loads into Isaac Lab (`BoosterRobotics/booster_train`), and the pose library uses the same joint
names in both.

## The five exercises, as the K1 does them

| # | Exercise | K1 movement (official joints) |
|---|---|---|
| 1 | **Seated Mountain + Breath Arm Sweep** (+ neck turns) | arms overhead (shoulder_pitch −2.75, roll ±1.3) on a 4 s inhale (**LEDs blue**) and down on a 6 s exhale (**warm white**); head yaw ±0.6 |
| 2 | **Seated Cat–Cow** | trunk tilts from the hips (hip_pitch −1.75 / −1.45), chest lift and gaze up, then round with chin down and arms hugging a ball |
| 3 | **Gentle Seated Twist** | **The K1 has no waist**, so both hip_roll joints turn ±0.3 together. With the thighs horizontal that axis is vertical, so the trunk turns over the planted thighs. The head adds ±0.35 |
| 4 | **Seated March + Leg Extension** | hands stay on the thighs; thigh lifts (hip_pitch −1.72); knee straightens partway (1.0) with toes up |
| 5 | **Seated Warrior II** | front knee opens (hip_roll 0.35), arms out at shoulder height, gaze over the front hand |

Around these come the posture setup ("scoot forward, feet flat hip-width, knees over ankles,
sit tall, shoulders down", which is the home position), guided relaxation, three check-ins and
the closing interview.

**LED language (K1, five RGB LEDs):** blue = breathe in, warm white = breathe out, lavender =
hold, green = I'm listening, warm light = I'm speaking, amber = stopped. The colours stay steady
and never flash.

## Simulation results, K1 (whole session ≈ 14 min plus live conversation)

* **Stays seated for the whole session.** It is never off the seat except for brief lift-offs
  (2.6 s in total) during leg lifts.
* Peak torque is **≤ 44 % of the official limit** (ankles during leg lifts); worst tracking error is 8°.
* Net shift on the chair after the leg block: **3.9 cm** (peak 8.9 cm during the lifts). Use a
  non-slip seat pad, and re-check the position at check-in 2.
* Problems found in simulation and fixed for the K1:
  1. T1 arm gains saturated the K1's 14 Nm arm motors and **the robot fell off the chair**.
     The official K1 gains fixed it.
  2. In "hold the sides of your chair", the K1's shorter arms **hooked under the seat** and
     stuck at a 60° error. The K1 now keeps its hands on its thighs, and the script offers both.
  3. The twist had to be rebuilt without a waist joint.

## Operating the K1 (from the Booster K1 quick guide)

| | |
|---|---|
| Power on | battery in (light side up) → hold power 3 s → keep still about 1 min until the chime |
| Power off | PREP → lay flat → hold power 3 s |
| **DAMP (limp, safe fallback)** | **L2 + Back**. The facilitator keeps the pad in hand for the whole session |
| PREP (stiff stand) | L2 + Start |
| Network | Ethernet: PC 192.168.10.10/24 → `ssh booster@192.168.10.102`; Wi-Fi: IP from the Booster App. Change the default password |
| SDK | `pip install boosteros` (Python ≥ 3.10, firmware ≥ 1.7) |
| First test | `from boosteros.robots.booster import BoosterRobot; r = BoosterRobot(); print(r.robot_info, r.get_mode(), len(r.list_joints()))` → `Booster K1, prepare, 22` |

Button maps can change with firmware; see Joystick Control in the Booster docs.

### Seated bring-up procedure (do this before any session with people)

Booster's guide says: **use a hoist for CUSTOM-mode or low-level joint code.** CARE drives all
22 joints in custom mode, so:

1. **Robot on the hoist and seated on its chair**, in DAMP (L2 + Back). Clear 2 m × 2 m.
2. Start the bridge: `CARE_BACKEND=booster CARE_ROBOT=k1 uvicorn server:app --port 8080`.
   `connect()` checks that the robot's joint order matches `joint_map_k1.json`, sends
   `seated_tall`, and only then calls `set_mode("custom")`.
3. Run each block alone at half speed (`/session/start {"speed_scale": 0.5}`) with the pad in hand.
   Watch the leg block for creep on the seat.
4. Repeat without the hoist, still with no one within 3 m.
5. Then a staff-only pilot session, then participants.

**Stop vs. DAMP:** "Booster, stop" (or `/safety/stop`) stops speech and movement and returns
slowly to `seated_tall`; the robot stays powered and seated. DAMP makes the robot limp. Seated
on a 24 cm chair it slumps rather than falls from standing, but it can still tip sideways, so
DAMP is the emergency stop only.

## Bridge API (excerpt; full spec in `api/openapi.yaml`)

| Endpoint | Does |
|---|---|
| `POST /speech/say` `{text, output: room|robot, motion}` | speak, optionally with a pose; `robot` uses boosteros `Speech.synthesize` → `play_sound` |
| `POST /motion/pose` `{pose \| joints, duration_s}` | min-jerk move inside the seated envelope; anything that could stand it up → 422 |
| `POST /light` `{cue: "inhale"}` or `{rgb: [r,g,b]}` | K1 LEDs via `light_manager.set_color` |
| `POST /session/start · /cue · /skip · /pause · /resume`, `GET /session/state · /record` | run the protocol |
| `POST /safety/stop` | soft stop (stays seated) |
| `POST /safety/estop` `{confirm: true}` | DAMP |
| `GET /health` | backend, mode, battery, fall state, readiness |

`POST /locomotion/move` always returns 409, because the robot never walks during CARE.
