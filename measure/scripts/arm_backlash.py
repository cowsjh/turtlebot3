"""Arm play the servo encoders do not see: the gripper's place in the Pi camera picture when a joint reaches the same
target from below and from above, against the joint position /joint_states reports.

    python3 measure/scripts/arm_backlash.py --color green    # robot bringup running, tape on the gripper, 40 cm clear
    python3 measure/scripts/arm_backlash.py --analyze DIR --color green
    python3 measure/scripts/arm_backlash.py --selftest
    against the Isaac virtual robot (no tape there: the reading gap only), any --color, in the sim's own domain

The arm goes to POSE (stretched forward, the gripper in the upper part of the Pi camera picture: the same pose as
camera_capture_delay.py). For each joint in JOINTS_TESTED, CYCLES times: from target - SIDE up to the target, hold, take
frames; from target + SIDE down to it, hold, take frames. Small steps around the target first give the picture's
px per rad for that joint (joint1 moves the tape across, joints 2-4 up and down). Per joint:
  reading gap   = mean joint position after "from below" minus after "from above" (/joint_states: what the servo's
                  output-shaft encoder sees: position error left by the servo's controller, measure item 11)
  picture gap   = the same in the tape's picture position, in rad through px/rad
  unseen play   = picture gap - reading gap: play after the encoder (horn, brackets, link flex), which the sim's joint
                  model does not have
The Dynamixel encoder sits on the output shaft, so gear backlash shows in the reading, not as unseen play.
"""
import sys
import time
import warnings
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from camera_capture_delay import COLORS, POSE  # noqa: E402  same pose and tape colours

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
JOINTS_TESTED = [0, 1, 2, 3]
# SIDE: enough to take up the play; POSE's joint3 (-0.85) is 0.09 above its limit (-0.942), so not more
SIDE, CYCLES, HOLD, FRAMES = 0.06, 3, 2.0, 8  # rad, round trips, s to settle, frames per hold
STEPS = (-0.04, -0.02, 0.0, 0.02, 0.04)  # rad around the target for px/rad (each from 0.03 below: joint3 >= -0.92)


def tape_xy(jpegs, color):
    """(x, y) of the tape per frame (mean of its blobs), nan where none."""
    out = []
    for buf in jpegs:
        hsv = cv2.cvtColor(cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2HSV)
        mask = sum(cv2.inRange(hsv, lo, hi) for lo, hi in COLORS[color])
        n, _, stats, cent = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
        big = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= 30]
        out.append(np.average(cent[big], axis=0, weights=stats[big, cv2.CC_STAT_AREA]) if big else [np.nan, np.nan])
    return np.array(out, float)


def joint_result(holds, steps, j, axis):
    """holds: [(side -1 below / +1 above, q (4,), px (2,))]; steps: [(q (4,), px (2,))] -> dict in deg."""
    qs = np.array([q[j] for q, _ in steps])
    ps = np.array([p[axis] for _, p in steps])
    reading = np.mean([q[j] for s, q, _ in holds if s < 0]) - np.mean([q[j] for s, q, _ in holds if s > 0])
    ok = np.isfinite(ps)
    below = [(q[j], p[axis]) for s, q, p in holds if s < 0 and np.isfinite(p[axis])]
    above = [(q[j], p[axis]) for s, q, p in holds if s > 0 and np.isfinite(p[axis])]
    if ok.sum() < 3 or not below or not above:  # no tape (the sim): the reading gap only
        return {'px_per_rad': np.nan, 'reading_deg': np.degrees(reading), 'picture_deg': np.nan,
                'unseen_deg': np.nan, 'n': (0, 0)}
    px_per_rad = np.polyfit(qs[ok], ps[ok], 1)[0]
    picture = (np.mean([p for _, p in below]) - np.mean([p for _, p in above])) / px_per_rad
    spread = np.std([p for _, p in below] + [p for _, p in above]) / abs(px_per_rad)
    return {'px_per_rad': px_per_rad, 'reading_deg': np.degrees(reading), 'picture_deg': np.degrees(picture),
            'unseen_deg': np.degrees(picture - reading), 'n': (len(below), len(above))}


def analyze(run, color):
    warnings.filterwarnings('ignore', 'Mean of empty slice')  # frames without the tape (the sim has none)
    d = np.load(run / 'data.npz', allow_pickle=True)
    print(f'{"joint":7s} {"px/rad":>8s} {"reading gap":>12s} {"picture gap":>12s} {"unseen play":>12s}  (deg, below - above)')
    out = {}
    for j in JOINTS_TESTED:
        key = f'j{j}'
        if f'{key}_hold_q' not in d:
            continue
        hold_px = [np.nanmean(tape_xy(f, color), axis=0) for f in d[f'{key}_hold_img']]
        step_px = [np.nanmean(tape_xy(f, color), axis=0) for f in d[f'{key}_step_img']]
        r = joint_result(list(zip(d[f'{key}_hold_side'], d[f'{key}_hold_q'], hold_px)),
                         list(zip(d[f'{key}_step_q'], step_px)), j, 0 if j == 0 else 1)
        out[JOINTS[j]] = r
        print(f'{JOINTS[j]:7s} {r["px_per_rad"]:8.0f} {r["reading_deg"]:12.3f} {r["picture_deg"]:12.3f} '
              f'{r["unseen_deg"]:12.3f}')
    return out


def record(color):
    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, JointState
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node('arm_backlash')
    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    last = {}
    node.create_subscription(JointState, '/joint_states', lambda m: 'joint1' in m.name and last.__setitem__(
        'q', [m.position[m.name.index(n)] for n in JOINTS]), 50)
    node.create_subscription(CompressedImage, '/pi_camera/image_raw/compressed',
                             lambda m: last.__setitem__('img', (time.monotonic(), bytes(m.data))), qos_profile_sensor_data)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def move(q, seconds):
        if not arm.wait_for_server(timeout_sec=20.0):
            sys.exit('no /arm_controller/follow_joint_trajectory: is the bringup up?')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [JointTrajectoryPoint(positions=[float(v) for v in q], velocities=[0.0] * 4,
                                                       time_from_start=Duration(sec=int(seconds),
                                                                                nanosec=int(seconds % 1 * 1e9)))]
        handle = arm.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, handle)
        if not handle.result().accepted:
            sys.exit('trajectory rejected')
        rclpy.spin_until_future_complete(node, handle.result().get_result_async())

    def grab():
        """Settle, then FRAMES fresh frames and the mean joint reading over them."""
        spin(HOLD)
        imgs, qs, seen = [], [], None
        end = time.monotonic() + 10
        while len(imgs) < FRAMES and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            if 'img' in last and last['img'][0] != seen:
                seen = last['img'][0]
                imgs.append(last['img'][1])
                qs.append(last['q'])
        return imgs, np.mean(qs, axis=0)

    spin(3.0)
    if 'q' not in last or 'img' not in last:
        sys.exit('no /joint_states or /pi_camera/image_raw/compressed')
    start = list(last['q'])
    input(f'arm to {POSE} (stretched forward), then each joint +-{SIDE} rad around it, {CYCLES} round trips '
          f'(about {len(JOINTS_TESTED) * (CYCLES * 2 * 2.5 + len(STEPS) * 3.5 + 4) / 60:.0f} min). {color} tape on '
          f'the gripper, a hand near the 12 V switch. Enter to start ')
    move(POSE, 5.0)
    data = {}
    for j in JOINTS_TESTED:
        key = f'j{j}'
        step_q, step_img = [], []
        for s in STEPS:  # px per rad, each step from below so the play sits the same way
            q = list(POSE)
            q[j] += s - 0.03
            move(q, 1.0)
            q[j] += 0.03
            move(q, 1.0)
            imgs, qm = grab()
            step_q.append(qm)
            step_img.append(imgs)
        hold_side, hold_q, hold_img = [], [], []
        for _ in range(CYCLES):
            for side in (-1, 1):
                q = list(POSE)
                q[j] += side * SIDE
                move(q, 1.5)
                move(POSE, 1.5)
                imgs, qm = grab()
                hold_side.append(side)
                hold_q.append(qm)
                hold_img.append(imgs)
        print(f'  {JOINTS[j]} done', flush=True)
        data.update({f'{key}_step_q': np.array(step_q), f'{key}_step_img': np.array(step_img, dtype=object),
                     f'{key}_hold_side': np.array(hold_side), f'{key}_hold_q': np.array(hold_q),
                     f'{key}_hold_img': np.array(hold_img, dtype=object)})
    move(start, 5.0)
    out = Path(__file__).resolve().parents[1] / 'bags' / time.strftime('%Y-%m-%d_%H%M%S_backlash')
    out.mkdir(parents=True)
    np.savez(out / 'data.npz', **data)
    print(f'saved {out}')
    node.destroy_node()
    rclpy.shutdown()
    return out


def selftest():
    """Synthetic joint: 0.3 deg left by the servo controller (in the reading), 0.5 deg more after the encoder."""
    rng = np.random.default_rng(0)
    j, k = 0, 800.0  # px per rad
    steps = [(np.r_[s, 0, 0, 0], np.r_[320 + k * s + rng.normal(0, 0.3), 100]) for s in STEPS]
    holds = []
    for _ in range(CYCLES):
        for side in (-1, 1):
            q = side * np.radians(0.15)  # from below it stops short, from above it stays over: reading gap -0.3
            shown = q + side * np.radians(0.25)  # and the link lags 0.25 more each way: unseen -0.5
            holds.append((side, np.r_[q, 0, 0, 0], np.r_[320 + k * shown + rng.normal(0, 0.3), 100]))
    r = joint_result(holds, steps, j, 0)
    assert abs(r['reading_deg'] + 0.3) < 0.02 and abs(r['unseen_deg'] + 0.5) < 0.05, r
    print('selftest ok')


if __name__ == '__main__':
    args = sys.argv[1:]
    color = args[args.index('--color') + 1] if '--color' in args else None
    if '--selftest' in args:
        selftest()
    elif not color or color not in COLORS:
        sys.exit(f'--color one of {sorted(COLORS)}: the tape on the gripper')
    elif '--analyze' in args:
        analyze(Path(args[args.index('--analyze') + 1]), color)
    else:
        analyze(record(color), color)
