"""One measurement run on the real robot: records a rosbag while it moves the arm or the wheels through fixed
segments, so analyze.py can compute several items of measure/README.md from the same data. Bring the robot up first
(ros2 launch turtlebot_bringup robot.launch.py).
    python3 measure/scripts/run.py arm      # arm clear of anything (about 5 min, ends in stow)
    python3 measure/scripts/run.py wheel    # wheels off the floor (about 20 s)
    python3 measure/scripts/run.py stiction # arm clear of anything (about 4 min, ends in stow)
    add --sim-time against the Isaac virtual robot (mode:=virtual runs on its /clock): segments, holds and the bag
    then use sim time, so the run means the same however fast Isaac goes. --no-camera leaves camera_info out.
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
"""
import json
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
from std_msgs.msg import Float64MultiArray
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
STOW = [0.0, -1.7191, 1.2303, 0.7583]  # model/turtlebot.srdf group_state "stow"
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
TOPICS = ['/joint_states', '/arm_controller/controller_state', '/imu', '/odom', '/cmd_vel',
          '/camera/color/camera_info', '/rosout']  # camera_info carries the image stamps without the image data


class Run:
    def __init__(self, out, sim_time=False):
        self.node = rclpy.create_node('measure_run', parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
        self.arm = ActionClient(self.node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.cmd_vel = self.node.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.profile = self.node.create_publisher(Float64MultiArray, '/profile_controller/commands', 10)
        self.out = out
        self.segments = []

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

            def __exit__(self, *exc):
                run.segments.append({'kind': kind, 'start': self.start, 'end': run.now(), **info})
                (run.out / 'segments.json').write_text(json.dumps(run.segments, indent=1))
        return Window()

    def move(self, points):
        if not self.arm.wait_for_server(timeout_sec=20.0):
            sys.exit('no /arm_controller/follow_joint_trajectory: is the robot up?')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [JointTrajectoryPoint(positions=list(q), velocities=list(v),
                                                       time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9)))
                                  for q, v, t in points]
        handle = self.arm.send_goal_async(goal)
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
        self.profile.publish(Float64MultiArray(data=[float(acceleration), float(velocity)]))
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


def main():
    args = sys.argv[1:]
    no_camera, sim_time = '--no-camera' in args, '--sim-time' in args
    args = [a for a in args if a not in ('--no-camera', '--sim-time')]
    if args not in (['arm'], ['wheel'], ['stiction']):
        sys.exit(__doc__)
    mode = args[0]
    topics = [t for t in TOPICS if not (no_camera and t.startswith('/camera'))]
    out = Path(__file__).resolve().parent.parent / 'bags' / f'{datetime.now():%Y-%m-%d_%H%M%S}_{mode}'
    out.mkdir(parents=True)
    bag = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(out / 'bag'), *(['--use-sim-time'] if sim_time else []),
                            '--topics', *topics],
                           stdout=open(out / 'record.log', 'w'), stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        run = Run(out, sim_time)
        end = time.monotonic() + 20.0
        while sim_time and run.now() == 0.0:  # no /clock yet
            if time.monotonic() > end:
                sys.exit('no /clock after 20 s: is Isaac playing (turtlebot.sensors publishes it)?')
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
        else:
            run.still(5.0, arm=False)
            run.wheels()
        run.hold(1.0)
    finally:
        bag.send_signal(signal.SIGINT)
        bag.wait(timeout=20)
        rclpy.shutdown()
    print(f'done: {out}\n  python3 measure/scripts/analyze.py {out}')


if __name__ == '__main__':
    main()
