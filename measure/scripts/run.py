"""One measurement run on the real robot: records a rosbag while it moves the arm or the wheels through fixed
segments, so analyze.py can compute several items of measure/README.md from the same data. Bring the robot up first
(ros2 launch waffle_bringup robot.launch.py).
    python3 measure/scripts/run.py arm      # arm clear of anything (about 5 min, ends in stow)
    python3 measure/scripts/run.py wheel    # wheels off the floor (about 20 s)
    python3 measure/scripts/run.py stiction # arm clear of anything (about 4 min, ends in stow)
    python3 measure/scripts/run.py drive    # on the floor, 0.6 m clear ahead and behind (about 3 min; asks for two
                                            # tape readings, Enter skips; run it in a terminal)
    add --tape-only to drive for just the tape and spin parts
    python3 measure/scripts/run.py gripper  # nothing between the fingers, a caliper at hand (asks for six gaps)
    python3 measure/scripts/run.py gripper_speed  # nothing between the fingers (about 30 s): open-close speed
                                            # (measure/scripts/gripper_speed.py)
    python3 measure/scripts/run.py wheel_full  # wheels off the floor (about 2.5 min)
    python3 measure/scripts/run.py spin     # on a hard floor, a box on the robot's left within 1 m, 0.3 m clear
                                            # around (about 4 min): wheel separation (measure/scripts/spin.py)
    python3 measure/scripts/run.py weight   # a known weight (90-200 g) at hand, arm clear (about 2 min; asks for the
                                            # grams, then to hang and remove it; run it in a terminal)
    add --sim-time against the Isaac virtual robot (mode:=virtual runs on its /clock): segments, holds and the bag
    then use sim time, so the run means the same however fast Isaac goes. --no-camera leaves camera_info out.
    add --twin in parallel mode: the arm and gripper action goals go to the sim robot too (twin/fanout.py, domain 30),
    at the same time as to the real one; twin/parallel.py --fanout relays the topics (twin/parallel_on_box.sh).
Output: measure/bags/<yyyy-mm-dd_HHMMSS>_<arm|wheel>/ (the bag plus segments.json, the time window of each segment).

Segments, in order:
    arm     still   stow pose held 10 s: IMU bias and noise, stow error, holding current, joint_states period
            step    per joint a 0.3 rad step over 0.5 s out and back: delay, overshoot, settling (latency)
            raw     per joint a 0.1 rad step out and back with the servo profile off: stiffness, damping, armature
            sweep   per joint a constant-speed sweep up and down at 0.2 and 0.5 rad/s: gear friction
    wheel   still   robot held 5 s: IMU bias and noise, joint_states period
            wheel   0.1 m/s and 0.5 rad/s cmd_vel steps: wheel delay and tracking
    stiction creep  per joint, at its sweep pose and at stow, a 0.01 rad/s creep up and down from rest, twice:
                    the current at breakaway (static friction)
    drive   move    at three speed pairs, 0.15 m and 0.04 m forward and back, 0.35 rad and 0.12 rad each way: drive
                    until odom shows the target, send zero, wait 1.5 s; odom at the stop command and after (stopping)
            tape    0.5 m forward at 0.1 m/s, then the distance on a tape (mm): wheel radius
            spin    two turns in place at 0.5 rad/s, then how far off the start heading (deg, + = ccw): wheel separation
    wheel_full wcmd cmd_vel profiles at 50 Hz: linear and angular steps (slow to the 0.26 m/s / 1.82 rad/s caps,
                    and back), ramps, a reversal, sines at 0.5 and 2 Hz, 30 s at 0.1 m/s: wheel tracking
    spin    spin    still, SPIN_TURNS turns in place by odom, still; SPIN_REPEATS each way: odom against the box
                    face's angle in /scan (and the gyro) gives the real turn, so the wheel separation
    weight  weight  link4-5 level forward (WEIGHT_POSE), reached from below (lift: against gravity) and from above
                    (back), WEIGHT_CYCLES times each, without and then with the weight at the gripper: the servo
                    stiffness and torque per ampere (measure/scripts/weight.py)
    gripper grip    the gripper at six joint positions from open to closed, then the gap between the finger pads on a
                    caliper (mm): finger travel per servo angle
    gripper_speed gspeed fully open to closed and back, each commanded over GSPEED_T (faster than the servo can go),
                    GSPEED_CYCLES times: the servo profile's top finger speed and the travel time
"""
import json
import math
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
STOW = [0.0, -1.7191, 1.2303, 0.7583]  # model/waffle.srdf group_state "stow"
# Per joint: the other joints' pose and the sweep range (rad). Checked by planar FK against the URDF, including the
# moves from and to stow: the arm stays above the chassis, lidar and camera (lowest point 0.13 m above link1).
SWEEPS = {
    'joint1': ([0.0, 0.0, -0.9, 0.0], (-0.8, 0.8)),
    'joint2': ([0.0, 0.0, -0.8, 0.0], (-0.5, 0.5)),
    'joint3': ([0.0, 0.0, 0.0, 0.0], (-0.85, 0.3)),
    'joint4': ([0.0, 0.0, -0.8, 0.0], (-1.0, 1.0)),
}
SPEEDS = (0.2, 0.5)  # rad/s
CYCLES = 2  # up-down round trips per speed
STEP = 0.3  # rad
RAW_STEP = 0.1  # rad, small enough that the servo's PWM stays below its limit (P 800 saturates at 0.217 rad)
DT = 0.1  # s between sweep trajectory points
CREEP, CREEP_SPEED = 0.03, 0.01  # rad, rad/s: slow enough that the current at breakaway is the static friction
DRIVE_SPEEDS = ((0.05, 0.3), (0.1, 0.5), (0.2, 1.0))  # (m/s, rad/s)
DRIVE_MOVES = (('lin', 0.15), ('lin', -0.15), ('ang', 0.35), ('ang', -0.35),
               ('lin', 0.04), ('lin', -0.04), ('ang', 0.12), ('ang', -0.12))
SETTLE = 1.5  # s after the stop command
WHEEL_PROFILES = (  # (name, linear or angular, duration s, f(t) -> value)
    *((f'step lin {v:+.2f}', 'lin', 4.0, lambda t, v=v: v if t < 2.5 else 0.0) for v in (0.02, 0.05, 0.1, 0.2, 0.26, -0.1)),
    *((f'step ang {w:+.2f}', 'ang', 4.0, lambda t, w=w: w if t < 2.5 else 0.0) for w in (0.3, 1.0, 1.82, -1.0)),
    ('ramp lin 2 s', 'lin', 6.0, lambda t: 0.26 * min(t / 2, 1.0) if t < 3 else 0.26 * max(1 - (t - 3) / 2, 0.0)),
    ('ramp lin 1 s', 'lin', 4.0, lambda t: 0.26 * min(t, 1.0) if t < 2 else 0.26 * max(1 - (t - 2), 0.0)),
    ('reverse lin', 'lin', 5.5, lambda t: 0.15 if t < 2 else (-0.15 if t < 4 else 0.0)),
    ('sine lin 0.5 Hz', 'lin', 7.0, lambda t: 0.1 * math.sin(math.pi * t) if t < 6 else 0.0),
    ('sine lin 2 Hz', 'lin', 4.0, lambda t: 0.1 * math.sin(4 * math.pi * t) if t < 3 else 0.0),
    ('long lin 0.10', 'lin', 31.5, lambda t: 0.1 if t < 30 else 0.0),
)
SPIN_TURNS, SPIN_SPEED, SPIN_REPEATS = 2, 0.3, 2  # turns, rad/s (slow: no wheel slip), runs per direction
WEIGHT_POSE = [0.0, 0.0, 0.0, 0.0]  # link3 up, link4-5 level forward: gravity loads joint2-4, all toward +
WEIGHT_SIDE = 0.1  # rad: the start offset of each approach on joint2-4 (+ = the gravity side, so moving back lifts)
WEIGHT_CYCLES = 3
GRIPPER_STEPS = (0.0229, 0.020, 0.015, 0.010, 0.005, 0.0, -0.0063)  # gripper_left_joint, m (URDF range)
GSPEED_T, GSPEED_CYCLES = 0.1, 3  # s per commanded open/close (the servo profile limits the speed), round trips
ACTIONS = ('/arm_controller/follow_joint_trajectory', '/gripper_controller/follow_joint_trajectory')
TOPICS = ['/joint_states', '/arm_controller/controller_state', '/imu', '/odom', '/cmd_vel',
          '/camera/color/camera_info', '/rosout']  # camera_info carries the image stamps without the image data


class Run:
    def __init__(self, out, sim_time=False, twin=None):
        self.twin = twin  # twin/fanout.py Twin: the same commands to the sim robot
        self.node = rclpy.create_node('measure_run', parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
        self.arm = ActionClient(self.node, FollowJointTrajectory, ACTIONS[0])
        self.hand = ActionClient(self.node, FollowJointTrajectory, ACTIONS[1])
        self.joints = {}
        self.node.create_subscription(JointState, '/joint_states', lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.cmd_vel = self.node.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.profile = self.node.create_publisher(Float64MultiArray, '/profile_controller/commands', 10)
        self.out = out
        self.segments = []
        self.sim_time = sim_time
        self.pose = None  # odom (x, y, yaw)
        self.node.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def segment(self, kind, **info):
        """Context for one segment: stores its time window (the robot's header stamps use the same clock when the
        launch runs on this machine)."""
        run = self

        class Window:
            def __enter__(self):
                self.start = run.now()
                print(f'{kind} {info}', flush=True)
                return info  # results added inside the window go into segments.json

            def __exit__(self, *exc):
                run.segments.append({'kind': kind, 'start': self.start, 'end': run.now(), **info})
                (run.out / 'segments.json').write_text(json.dumps(run.segments, indent=1))
        return Window()

    def move(self, points, client=None, joints=JOINTS):
        client = client or self.arm
        if not client.wait_for_server(timeout_sec=20.0):
            sys.exit('no trajectory action server: is the robot up?')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        goal.trajectory.points = [JointTrajectoryPoint(positions=list(q), velocities=list(v),
                                                       time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9)))
                                  for q, v, t in points]
        if self.twin:
            self.twin.send_goal(FollowJointTrajectory, ACTIONS[client is self.hand], goal)
        handle = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, handle)
        if not handle.result().accepted:
            sys.exit('trajectory rejected')
        result = handle.result().get_result_async()
        rclpy.spin_until_future_complete(self.node, result)

    def to(self, q, seconds=4.0):
        self.move([(q, [0.0] * 4, seconds)])

    def hold(self, seconds):
        """Wait on the node's clock (sim time with --sim-time)."""
        end = self.now() + seconds
        while self.now() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def still(self, seconds=10.0, arm=True):
        if arm:
            self.to(STOW, 5.0)
            self.hold(1.0)
        with self.segment('still', target=STOW if arm else None):
            self.hold(seconds)

    def step(self, name):
        base, (lo, hi) = SWEEPS[name]
        i = JOINTS.index(name)
        q = list(base)
        q[i] = (lo + hi) / 2
        self.to(q)
        self.hold(1.0)
        for target in (q[i] + STEP, q[i]):
            p = list(q)
            p[i] = target
            with self.segment('step', joint=name, target=target, size=STEP):
                self.move([(p, [0.0] * 4, 0.5)])  # 0.1 s ran at the servo's top speed and shook the robot
                self.hold(2.0)

    def set_profile(self, acceleration, velocity):
        """Profile Acceleration / Velocity of joint1-4 (0 = none, -1 = the bringup's values)."""
        msg = Float64MultiArray(data=[float(acceleration), float(velocity)])
        self.profile.publish(msg)
        self.hold(0.3)

    def raw_step(self, name):
        base, (lo, hi) = SWEEPS[name]
        i = JOINTS.index(name)
        q = list(base)
        q[i] = (lo + hi) / 2
        self.to(q)
        self.hold(1.0)
        self.set_profile(0, 0)
        try:
            for target in (q[i] + RAW_STEP, q[i]):
                p = list(q)
                p[i] = target
                with self.segment('raw', joint=name, target=target, pose=p):
                    self.move([(p, [0.0] * 4, 0.02)])
                    self.hold(1.5)
        finally:
            self.set_profile(-1, -1)

    def sweep(self, name):
        base, (lo, hi) = SWEEPS[name]
        i = JOINTS.index(name)
        start = list(base)
        start[i] = lo
        self.to(start)
        for w in SPEEDS:
            n = max(2, round((hi - lo) / w / DT))
            points, t = [], 0.0
            for _ in range(CYCLES):
                for a, b in ((lo, hi), (hi, lo)):
                    for k in range(1, n + 1):
                        q = list(base)
                        q[i] = a + (b - a) * k / n
                        v = [0.0] * 4
                        v[i] = 0.0 if k == n else float(np.sign(b - a)) * w
                        t += (hi - lo) / w / n
                        points.append((q, v, t))
                    t += 0.5  # hold at the turn
                    points.append((q, [0.0] * 4, t))
            with self.segment('sweep', joint=name, speed=w, range=[lo, hi]):
                self.move(points)

    def creep(self, name):
        """From rest at q, creep up, return to q, creep down, return: both breakaways start at the same angle, so
        half their current difference cancels gravity."""
        base, (lo, hi) = SWEEPS[name]
        i = JOINTS.index(name)
        mid = list(base)
        mid[i] = (lo + hi) / 2
        for pose, q in (('sweep', mid), ('stow', STOW)):
            self.to(q)
            self.hold(1.0)
            for _ in range(2):
                for direction in (1, -1):
                    n = round(CREEP / CREEP_SPEED / DT)
                    points = []
                    for k in range(1, n + 1):
                        p = list(q)
                        p[i] = q[i] + direction * CREEP * k / n
                        v = [0.0] * 4
                        v[i] = 0.0 if k == n else direction * CREEP_SPEED
                        points.append((p, v, k * DT))
                    with self.segment('creep', joint=name, pose=pose, direction=direction, start_q=q[i]):
                        self.move(points)
                    self.to(q, 1.0)
                    self.hold(1.0)

    def wheels(self):
        for linear, angular in ((0.1, 0.0), (0.0, 0.5)):
            with self.segment('wheel', linear=linear, angular=angular):
                for value, seconds in ((1.0, 3.0), (0.0, 2.0)):
                    end = self.now() + seconds
                    while self.now() < end:
                        msg = TwistStamped()
                        msg.header.stamp = self.node.get_clock().now().to_msg()
                        msg.twist.linear.x, msg.twist.angular.z = value * linear, value * angular
                        self.cmd_vel.publish(msg)
                        rclpy.spin_once(self.node, timeout_sec=0.05)


    def send(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = linear, angular
        self.cmd_vel.publish(msg)

    def odom_from(self, p0, kind):
        """Distance along the start heading (m) or heading change (rad), unwrapped by the caller for turns."""
        x, y, yaw = self.pose
        if kind == 'lin':
            return (x - p0[0]) * math.cos(p0[2]) + (y - p0[1]) * math.sin(p0[2])
        return math.atan2(math.sin(yaw - p0[2]), math.cos(yaw - p0[2]))

    def drive_to(self, kind, target, speed):
        """Drive until odom shows the target, send zero, wait SETTLE. Turns count whole revolutions. Returns odom at
        the stop command and after the wait."""
        p0, turned, last = self.pose, 0.0, 0.0
        def travelled():
            nonlocal turned, last
            if kind == 'lin':
                return self.odom_from(p0, kind)
            d = self.odom_from(p0, kind)
            turned += math.atan2(math.sin(d - last), math.cos(d - last))
            last = d
            return turned
        while abs(travelled()) < abs(target):
            self.send(math.copysign(speed, target), 0.0) if kind == 'lin' else self.send(0.0, math.copysign(speed, target))
            rclpy.spin_once(self.node, timeout_sec=0.02)
        at_stop = travelled()
        end = self.now() + SETTLE
        while self.now() < end:
            self.send(0.0, 0.0)
            rclpy.spin_once(self.node, timeout_sec=0.02)
            travelled()
        return at_stop, travelled()

    def ask(self, prompt, number=True):
        """Read a line from the terminal; None in sim, without a terminal, or on Enter."""
        if self.sim_time or not sys.stdin.isatty():
            return None
        try:
            text = input(prompt).strip()
        except EOFError:
            return None
        return float(text) if text and number else None

    def wait_odom(self):
        end = time.monotonic() + 20.0
        while self.pose is None:
            if time.monotonic() > end:
                sys.exit('no /odom after 20 s')
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def spin(self):
        self.wait_odom()
        # odom's wheel separation, for spin.py: ros2 param over the robot's domain
        out = subprocess.run(['ros2', 'param', 'get', '/diff_drive_controller', 'wheel_separation'],
                             capture_output=True, text=True, timeout=30).stdout
        separation = float(out.split()[-1]) if 'value is' in out else None
        print(f'odom wheel_separation {separation}', flush=True)
        self.ask('hard floor, the box on the left within 1 m, 0.3 m clear around? Enter to start', False)
        for direction in (1.0, -1.0):
            for _ in range(SPIN_REPEATS):
                target = direction * SPIN_TURNS * 2 * math.pi
                with self.segment('spin', target=target, speed=SPIN_SPEED, separation=separation) as info:
                    self.hold(2.0)  # still: the box before
                    info['at_stop'], info['final'] = self.drive_to('ang', target, SPIN_SPEED)
                    self.hold(2.0)  # still: the box after (drive_to waited SETTLE already)
                print(f"  odom {math.degrees(info['final']):+.1f} deg", flush=True)

    def drive(self, moves=True):
        self.wait_odom()
        for linear, angular in DRIVE_SPEEDS if moves else ():
            for kind, target in DRIVE_MOVES:
                speed = linear if kind == 'lin' else angular
                with self.segment('move', motion=kind, target=target, speed=speed) as info:
                    info['at_stop'], info['final'] = self.drive_to(kind, target, speed)
                print(f"  odom {info['final']:+.4f} ({info['final'] - target:+.4f})", flush=True)
        with self.segment('tape', target=0.5, speed=0.1) as info:
            self.ask('tape: mark the robot position on the floor (a wheel axle edge), Enter to drive 0.5 m', False)
            info['at_stop'], info['final'] = self.drive_to('lin', 0.5, 0.1)
            info['tape_mm'] = self.ask(f"odom {info['final'] * 1e3:.1f} mm; distance on the tape (mm, Enter skips): ")
        self.drive_to('lin', -0.5, 0.1)
        with self.segment('spin', target=4 * math.pi, speed=0.5) as info:
            self.ask('spin: line up a mark with the robot heading, Enter to turn twice ccw', False)
            info['at_stop'], info['final'] = self.drive_to('ang', 4 * math.pi, 0.5)
            info['off_deg'] = self.ask(f"odom {math.degrees(info['final']):.1f} deg; heading past the mark "
                                       '(deg, + = further ccw, Enter skips): ')


    def wheel_full(self):
        for name, kind, seconds, f in WHEEL_PROFILES:
            with self.segment('wcmd', name=name, motion=kind):
                t0 = self.now()
                while (t := self.now() - t0) < seconds:
                    self.send(f(t), 0.0) if kind == 'lin' else self.send(0.0, f(t))
                    rclpy.spin_once(self.node, timeout_sec=0.02)

    def weight(self):
        self.to(WEIGHT_POSE, 4.0)  # first, so the pose shows before the questions
        grams = self.ask('weight to hang (g, Enter skips; weight.py needs it): ')
        for load in ('none', 'weight'):
            self.to(WEIGHT_POSE, 4.0)
            self.ask('hang the weight at the gripper tip, then Enter: ' if load == 'weight' else
                     'nothing on the gripper? Enter: ', number=False)
            for _ in range(WEIGHT_CYCLES):
                for approach, side in (('lift', 1.0), ('back', -1.0)):
                    self.to([q + side * WEIGHT_SIDE * (i > 0) for i, q in enumerate(WEIGHT_POSE)], 1.5)
                    self.hold(0.5)
                    with self.segment('weight', target=WEIGHT_POSE, load=load, approach=approach, weight_g=grams):
                        self.to(WEIGHT_POSE, 1.5)
                        self.hold(3.0)
        self.ask('remove the weight, then Enter: ', number=False)
        self.to(STOW, 5.0)

    def gripper(self):
        for target in GRIPPER_STEPS:
            with self.segment('grip', target=target) as info:
                self.move([([target], [0.0], 2.0)], self.hand, ['gripper_left_joint'])
                self.hold(1.0)
                info['present'] = self.joints.get('gripper_left_joint')
                info['gap_mm'] = self.ask(f"gripper_left_joint {info['present']:+.4f} m; gap between the finger pads "
                                          '(mm, Enter skips): ')
        self.move([([0.0], [0.0], 2.0)], self.hand, ['gripper_left_joint'])

    def gripper_speed(self):
        open_, closed = GRIPPER_STEPS[0], GRIPPER_STEPS[-1]
        self.move([([open_], [0.0], 2.0)], self.hand, ['gripper_left_joint'])
        self.hold(1.0)
        for _ in range(GSPEED_CYCLES):
            for target in (closed, open_):
                with self.segment('gspeed', target=target):
                    # the controller may report the goal missed (the servo is slower); the bag has the motion
                    self.move([([target], [0.0], GSPEED_T)], self.hand, ['gripper_left_joint'])
                    self.hold(2.0)
        self.move([([0.0], [0.0], 2.0)], self.hand, ['gripper_left_joint'])


def main():
    args = sys.argv[1:]
    no_camera, sim_time, tape_only = '--no-camera' in args, '--sim-time' in args, '--tape-only' in args
    fanout = '--twin' in args
    args = [a for a in args if a not in ('--no-camera', '--sim-time', '--tape-only', '--twin')]
    if args not in (['arm'], ['wheel'], ['stiction'], ['drive'], ['gripper'], ['gripper_speed'], ['wheel_full'], ['weight'], ['spin']):
        sys.exit(__doc__)
    mode = args[0]
    topics = [t for t in TOPICS if not (no_camera and t.startswith('/camera'))] + (['/scan'] if mode == 'spin' else [])
    out = Path(__file__).resolve().parent.parent / 'bags' / f'{datetime.now():%Y-%m-%d_%H%M%S}_{mode}'
    out.mkdir(parents=True)
    bag = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(out / 'bag'), *(['--use-sim-time'] if sim_time else []),
                            '--topics', *topics],
                           stdin=subprocess.DEVNULL,  # its keyboard controls would take the terminal from ask()
                           stdout=open(out / 'record.log', 'w'), stderr=subprocess.STDOUT)
    rclpy.init()
    twin = None
    try:
        if fanout:
            sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'twin'))
            from fanout import Twin
            twin = Twin()
        run = Run(out, sim_time, twin)
        end = time.monotonic() + 20.0
        while sim_time and run.now() == 0.0:  # no /clock yet
            if time.monotonic() > end:
                sys.exit('no /clock after 20 s: is Isaac playing (waffle.sensors publishes it)?')
            rclpy.spin_once(run.node, timeout_sec=0.1)
        run.hold(3.0)  # the recorder subscribes
        # a new node discovers a robot over Wi-Fi in several seconds (ros2 topic list asks the long-running daemon)
        end = time.monotonic() + 20.0
        while run.node.count_publishers('/joint_states') == 0:
            if time.monotonic() > end:
                sys.exit('no /joint_states after 20 s: is the robot up (same ROS_DOMAIN_ID)?')
            run.hold(0.5)
        if bag.poll() is not None:
            sys.exit(f'ros2 bag record exited, see {out / "record.log"}')
        if mode == 'arm':
            run.still()
            for name in JOINTS:
                run.step(name)
            for name in JOINTS:
                run.raw_step(name)
            for name in JOINTS:
                run.sweep(name)
            run.to(STOW, 5.0)
        elif mode == 'stiction':
            for name in JOINTS:
                run.creep(name)
            run.to(STOW, 5.0)
        elif mode == 'drive':
            run.drive(moves=not tape_only)
        elif mode == 'gripper':
            run.gripper()
        elif mode == 'gripper_speed':
            run.gripper_speed()
        elif mode == 'weight':
            run.weight()
        elif mode == 'spin':
            run.spin()
        elif mode == 'wheel_full':
            run.still(3.0, arm=False)
            run.wheel_full()
        else:
            run.still(5.0, arm=False)
            run.wheels()
        run.hold(1.0)
    finally:
        bag.send_signal(signal.SIGINT)
        bag.wait(timeout=20)
        if twin:
            twin.stop()
        rclpy.shutdown()
    print(f'done: {out}\n  python3 measure/scripts/analyze.py {out}')


if __name__ == '__main__':
    main()
