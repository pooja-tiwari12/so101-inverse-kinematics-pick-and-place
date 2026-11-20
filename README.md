# SO-101 arm: inverse kinematics and pick and place

Closed-form **inverse kinematics** for the SO-101 robot arm (give a block position in metres,
get the joint angles), tested in **MuJoCo** on random targets, then used for pick and place on the real arm
through [lerobot](https://github.com/huggingface/lerobot).

## Simulation: reaching random targets

![SO-101 inverse kinematics in MuJoCo](videos/so101_ik_simulation.gif)

Full video (65 s): [videos/so101_ik_simulation.mp4](videos/so101_ik_simulation.mp4). The gif shows the first 20 s.
For each random target in the workspace (the cube), the inverse kinematics computes the joints and the arm
moves there with the gripper closed.

## Real arm

![SO-101 real arm running the inverse kinematics](videos/so101_ik_real_arm.gif)

Full video: [videos/so101_ik_real_arm.mp4](videos/so101_ik_real_arm.mp4).

## How it works

**Inverse kinematics** ([`so101_inverse_kinematics.py`](so101_inverse_kinematics.py)), from a target point
`(x, y, z)` to the joint angles:
1. **Shoulder pan** points the arm at the target: `θ1 = −atan2(y, x − 0.0388)`, measured from the pan axis.
2. In the arm's vertical plane the problem becomes a **2-link arm**: the upper arm
   (`l3 = √(0.11257² + 0.028²)`, a bent link) and the forearm (`l4 = 0.1349`). `r` and `z` are the distances
   from the shoulder-lift axis to the wrist.
3. The **law of cosines** in the triangle (upper arm, forearm, `l5 = √(r² + z²)`) gives the shoulder-lift and
   elbow angles. The small angle `α1 = atan2(0.028, 0.11257)` corrects for the bend in the upper arm.
4. **Wrist flex** = `90° − θ2 − θ3`, so the gripper always points straight down. **Wrist roll** = shoulder pan.
5. **Grasp offset:** the target is the **block's centre**, not the fingertip. A fixed offset measured in MuJoCo
   (`GRASP_OFFSET`, 0.8 cm forward and 1.0 cm up) is subtracted first, so the block sits between the closed jaws.

**Check:** for 200 random targets in the workspace (x 12–25 cm, y ±15 cm, on the table), feeding the inverse
kinematics' joint angles back through the forward kinematics
([`so101_forward_kinematics.py`](so101_forward_kinematics.py)) puts the fingertip exactly on the target
(error 0.000 mm, no failures).

**Pick and place on the real arm** ([`hardware_pick_and_place_ik.py`](hardware_pick_and_place_ik.py)):
- **Positions instead of joint angles.** You give the block positions in metres: pick at (20, +10) cm, place at
  (20, −10) cm, block centre 1.3 cm above the table. The inverse kinematics computes every pose.
- **Pick:** above the block (5 cm up) with the gripper open → down → close → lift.
- **Place:** above the target → down → open → back up.
- **Safety:**
  - every pose is computed and checked against the joint limits **before** connecting, so an unreachable target
    stops the script and the arm never moves
  - steps are limited to 10°
  - the arm returns to where it started and disconnects at the end
- **Known-position test:** `MODE = "known_position"` moves to one point and holds it for 10 s, so you can measure
  where the fingertip really is.

## Files
| file | what it is |
|---|---|
| `so101_inverse_kinematics.py` | the inverse kinematics (with the grasp offset) |
| `so101_forward_kinematics.py` | the forward kinematics (written from scratch), used to check it |
| `run_mujoco_simulation_testIK.py` | MuJoCo: random targets in the workspace, reached with the inverse kinematics |
| `hardware_pick_and_place_ik.py` | pick and place on the real SO-101 (lerobot + so101-control) |
| `so101_mujoco_utils.py` | MuJoCo helpers: set a pose, send position commands, move smoothly, hold |
| `model/` | SO-101 robot description (URDF + MuJoCo), see [`model/README.md`](model/README.md) |
| `videos/` | the demo videos (mp4) and their previews (gif) |

## Run it
Uses [uv](https://docs.astral.sh/uv/) and Python 3.12:
```bash
uv sync
uv run mjpython run_mujoco_simulation_testIK.py        # random targets in MuJoCo (Mac: mjpython)
uv run python hardware_pick_and_place_ik.py            # real arm: set PORT, ROBOT_ID and MODE at the top first
```

## Credits
- SO-101 robot model: generated from CAD with [onshape-to-robot](https://github.com/Rhoban/onshape-to-robot);
  STS3215 motor properties adapted from [Open Duck Mini](https://github.com/apirrone/Open_Duck_Mini)
  (details in [`model/README.md`](model/README.md)).
- [so101-control](https://github.com/vi-vi-3482/so101-control) (GPL-3.0) and
  [lerobot](https://github.com/huggingface/lerobot) for the real arm; [MuJoCo](https://mujoco.org) for simulation.
