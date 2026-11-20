# hardware_pick_and_place_ik.py
#
# Pick and place on the real SO-101, using so101-control and lerobot.
# Instead of hand-typed joint angles, we give block positions in metres and the
# inverse kinematics (so101_inverse_kinematics.py, with the grasp offset) computes the joints.
#
#   MODE = "known_position"  -> move to one known point, hold, measure where it really is
#   MODE = "pick_and_place"  -> pick up a block at PICK_POSITION, place it at PLACE_POSITION

import time
import numpy as np
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from so101_control import move_to_joints, current_joints
from so101_inverse_kinematics import get_inverse_kinematics, GRASP_OFFSET

# ---------------------------------------------------------------- settings
PORT = "/dev/tty.usbmodem5B3D0487511"   # from lerobot-find-port
ROBOT_ID = "Pooja2"                     # the id used in lerobot-calibrate
MODE = "pick_and_place"                 # "known_position" or "pick_and_place"

# Height of the table surface in the robot's frame:
#   0.0    if the robot is clamped directly to the table
#  -0.015  if the robot sits on the 1.5 cm metal platform
TABLE_Z = 0.0

BLOCK_HALF = 0.013      # half the block size (2.6 cm block)
LIFT = 0.05             # how far above the block to approach and lift
OPEN, CLOSED = 50, 5    # gripper values (0-100)

# Positions in metres, measured from the robot base (x forward, y to the robot's left)
KNOWN_POSITION = [0.20, 0.00, 0.05]                    # check point, 5 cm up so nothing hits the table
PICK_POSITION = [0.20, 0.10, TABLE_Z + BLOCK_HALF]     # block center, robot's left
PLACE_POSITION = [0.20, -0.10, TABLE_Z + BLOCK_HALF]   # block center, robot's right

# Joint limits from model/so101_new_calib.xml (degrees)
JOINT_LIMITS = {
    'shoulder_pan': (-110.0, 110.0),
    'shoulder_lift': (-100.0, 100.0),
    'elbow_flex': (-96.8, 96.8),
    'wrist_flex': (-95.0, 95.0),
    'wrist_roll': (-157.2, 162.8),
}


def ik(position, gripper):
    # Joint angles for a block center at `position`, in so101-control's '.pos' format.
    # Stops the script if the target is out of reach or outside a joint limit.
    config = get_inverse_kinematics(position)
    config['gripper'] = gripper
    for joint, (low, high) in JOINT_LIMITS.items():
        angle = config[joint]
        if not np.isfinite(angle) or not low <= angle <= high:
            raise ValueError(f"Target {position} not reachable: {joint} = {angle:.1f} deg")
    return {f"{joint}.pos": float(value) for joint, value in config.items()}


def above(position):
    return [position[0], position[1], position[2] + LIFT]


def pick_up_block(position, duration):
    # Pick steps, as a list of (description, pose, seconds)
    return [
        ("move above block, gripper open", ik(above(position), OPEN), duration),
        ("move down to block", ik(position, OPEN), 1.0),
        ("close gripper", ik(position, CLOSED), 1.0),
        ("lift block", ik(above(position), CLOSED), 1.0),
    ]


def place_block(position, duration):
    # Place steps, as a list of (description, pose, seconds)
    return [
        ("move above target, gripper closed", ik(above(position), CLOSED), duration),
        ("move down to target", ik(position, CLOSED), 1.0),
        ("open gripper", ik(position, OPEN), 1.0),
        ("move back up", ik(above(position), OPEN), 1.0),
    ]


# ------------------------------- plan every pose BEFORE connecting to the robot
# If any target is unreachable, ik() stops the script here and the robot never moves.
if MODE == "known_position":
    plan = [("move to known position", ik(KNOWN_POSITION, OPEN), 2.0)]
    fingertip = np.array(KNOWN_POSITION) - GRASP_OFFSET
    print("Known-position test. While it holds, measure:")
    print(f"  fingertip should be {(fingertip[0] - 0.0388) * 100:.1f} cm in front of the shoulder-pan axis,")
    print(f"  {fingertip[1] * 100:.1f} cm to the side, {(fingertip[2] - TABLE_Z) * 100:.1f} cm above the table")
elif MODE == "pick_and_place":
    plan = pick_up_block(PICK_POSITION, 2.0) + place_block(PLACE_POSITION, 2.0)
    print("Pick and place. Put the block center at:")
    print(f"  pick : x = {PICK_POSITION[0] * 100:.1f} cm, y = {PICK_POSITION[1] * 100:+.1f} cm (robot's left)")
    print(f"  place: x = {PLACE_POSITION[0] * 100:.1f} cm, y = {PLACE_POSITION[1] * 100:+.1f} cm (robot's right)")
else:
    raise ValueError(f"Unknown MODE: {MODE}")

# --------------------------------------------------------- connect to robot
robot = SO101Follower(SO101FollowerConfig(
    port=PORT,
    id=ROBOT_ID,
    use_degrees=True,           # joints in degrees, same as the simulation
    max_relative_target=10.0,   # safety: never jump more than 10 deg in one step
))
robot.connect(calibrate=False)  # use the existing calibration file

try:
    starting_pose = current_joints(robot)       # remember where the arm started

    for step, (description, pose, duration) in enumerate(plan, start=1):
        print(f"[{step}/{len(plan)}] {description}")
        move_to_joints(robot, pose, duration_s=duration)

    if MODE == "known_position":
        print("Holding for 10 s - measure the fingertip position now")
        time.sleep(10.0)

    print("Returning to the starting pose")
    move_to_joints(robot, starting_pose, duration_s=2.0)

finally:
    # Always runs, even if something fails or you press Ctrl+C
    robot.disconnect()   # NOTE: torque turns off here, so the arm goes limp
