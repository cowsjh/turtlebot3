"""Camera delivery delay on this machine: image stamp -> arrival, for the D435 and the Pi camera (measure/README.md 4).

    python3 measure/scripts/camera_latency.py [seconds] [--depth N] [--ping HOST] [--sim-time]
        seconds   default 60; the robot bringup running, robot still
        --depth   image subscription queue, default 10: every frame that arrives is counted, also those the Wi-Fi
                  delivers in a burst. 1 is what a latest-frame consumer (a policy, a viewer) gets: of a burst it keeps
                  the last frame only, so fewer frames and a delay biased to the least late one
        --ping    host to ping during the run, default the robot ($ROS_STATIC_PEERS, ~/autobot_env): the network's
                  round trip goes next to the result, since the delays follow the Wi-Fi of the moment
        --sim-time against the Isaac virtual robot (mode:=virtual): arrival and duration on /clock, no ping; the
                  delays should come out as the sim's ros:latency_s (sim/build_robot.py CAMERA_LATENCY)

Listens, moves nothing. For each topic it takes arrival time minus header stamp. The robot's clock and this machine's
are not the same clock, so each delay is also given against /joint_states (stamped by the board read, a small message
on the same path): that difference does not depend on the clock offset. camera_info is small and reliable; the
compressed image is what a viewer or a policy actually waits for (best effort, about 50 KB a frame over the Wi-Fi).

The Pi camera's stamp is the node time when camera_ros gets the frame (use_node_time), after exposure, readout and
the ISP, so its delay here starts later than the D435's, whose stamp is the sensor's frame time.
"""
import os
import re
import subprocess
import sys

import numpy as np
import rclpy
import rclpy.parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState

TOPICS = (('/joint_states', JointState, 10),
          ('/camera/color/camera_info', CameraInfo, qos_profile_sensor_data),
          ('/camera/color/image_raw/compressed', CompressedImage, None),
          ('/pi_camera/camera_info', CameraInfo, qos_profile_sensor_data),
          ('/pi_camera/image_raw/compressed', CompressedImage, None))


def option(args, name, default):
    if name in args:
        i = args.index(name)
        value = args[i + 1]
        del args[i:i + 2]
        return value
    return default


def main():
    args = sys.argv[1:]
    sim_time = '--sim-time' in args
    if sim_time:
        args.remove('--sim-time')
    depth = int(option(args, '--depth', 10))
    host = option(args, '--ping', '' if sim_time else (os.environ.get('ROS_STATIC_PEERS') or '').split(';')[0].strip())
    duration = float(args[0]) if args else 60.0
    image_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT)
    # ping 5 times a second for the whole run; its summary line gives the round trip
    ping = subprocess.Popen(['ping', '-q', '-i', '0.2', '-w', str(int(duration)), host], stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True) if host else None
    rclpy.init()
    node = rclpy.create_node('camera_latency', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)]
                             if sim_time else [])
    while sim_time and rclpy.ok() and node.get_clock().now().nanoseconds == 0:  # wait for the first /clock
        rclpy.spin_once(node, timeout_sec=0.1)
    rows = {t: [] for t, _, _ in TOPICS}  # (stamp s, arrival s)

    def keep(topic):
        def cb(msg):
            now = node.get_clock().now().nanoseconds * 1e-9
            rows[topic].append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, now))
        return cb

    for topic, kind, qos in TOPICS:
        node.create_subscription(kind, topic, keep(topic), qos or image_qos)
    print(f'listening {duration:.0f} s, image queue {depth}, ping {host or "off"}', flush=True)
    end = node.get_clock().now().nanoseconds * 1e-9 + duration
    while rclpy.ok() and node.get_clock().now().nanoseconds * 1e-9 < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    delay = {t: np.array([a - s for s, a in r]) for t, r in rows.items() if len(r) > 1}
    if '/joint_states' not in delay:
        sys.exit('no /joint_states: is the bringup running on this domain?')
    base = np.median(delay['/joint_states'])
    # Hz: frames received per second; stamp Hz: from the stamp spacing, what the camera sent
    print(f"{'topic':40s} {'n':>5s} {'Hz':>5s} {'stamp Hz':>8s} {'median':>8s} {'p10':>7s} {'p90':>7s} "
          f"{'vs joint_states':>16s}  (ms)")
    for topic, _, _ in TOPICS:
        if topic not in delay:
            print(f'{topic:40s} nothing received')
            continue
        d, stamps = delay[topic], np.array([s for s, _ in rows[topic]])
        hz = 1 / np.median(np.diff(stamps))
        print(f'{topic:40s} {len(d):5d} {len(d) / duration:5.1f} {hz:8.1f} {np.median(d) * 1e3:8.1f} '
              f'{np.percentile(d, 10) * 1e3:7.1f} '
              f'{np.percentile(d, 90) * 1e3:7.1f} {(np.median(d) - base) * 1e3:+16.1f}')
    if ping:
        out = ping.communicate()[0]
        rtt = re.search(r'= ([\d.]+)/([\d.]+)/([\d.]+)/([\d.]+) ms', out)
        loss = re.search(r'([\d.]+)% packet loss', out)
        print(f'ping {host}: ' + (f'rtt min/avg/max {rtt[1]}/{rtt[2]}/{rtt[3]} ms, mdev {rtt[4]} ms' if rtt else 'no reply')
              + (f', loss {loss[1]} %' if loss else ''))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
