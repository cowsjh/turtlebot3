"""Floor driving from teleop bags: how hard the robot speeds up and slows down, whether the body follows the wheels
(no slip), and the delay from /cmd_vel to /odom (measure/README.md 8).

    python3 measure/scripts/floor_accel.py BAG_DIR [BAG_DIR ...]    # e.g. ~/.ros/autobot_bags/teleop_twin_20261202_*

Reads /cmd_vel (TwistStamped, receive time), /odom (header stamp) and /imu. On a 50 Hz grid:
  accel        d/dt of the odom forward speed (0.2 s mean): the wheels' acceleration
  slip check   IMU linear_acceleration.x (0.5 s mean, minus its median at rest) against the wheels' acceleration
               (0.5 s mean) where |a| > 0.05 m/s^2: slope 1 means the body speeds up and slows down with the wheels
  delay        the shift of the odom speed that best matches the commanded speed (squared error)
Odom twist after a Wi-Fi gap (> 0.1 s between messages) spikes from the jump in position: samples with |v| > 0.3 or
|w| > 2 and the gaps themselves are left out.
"""
import sys

import numpy as np

G = 0.02  # s, grid


def read(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=['/cmd_vel', '/odom', '/imu']))
    cmd, odom, imu = [], [], []
    while r.has_next():
        topic, data, t = r.read_next()
        m = deserialize_message(data, get_message(types[topic]))
        if topic == '/cmd_vel':
            tw = m.twist if hasattr(m, 'twist') else m
            cmd.append((t * 1e-9, tw.linear.x, tw.angular.z))
        else:
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if topic == '/odom':
                odom.append((stamp, m.twist.twist.linear.x, m.twist.twist.angular.z))
            else:
                imu.append((stamp, m.linear_acceleration.x))
    return np.array(cmd), np.array(odom), np.array(imu)


def mean(x, n):
    return np.convolve(x, np.ones(n) / n, 'same')


def analyze(cmd, odom, imu):
    """-> (wheel accel samples while moving, (imu, wheel) accel pairs, delay s), or None if too short."""
    odom = odom[(np.abs(odom[:, 1]) < 0.3) & (np.abs(odom[:, 2]) < 2.0)]
    if len(cmd) < 10 or len(odom) < 10:
        return None
    t = np.arange(max(cmd[0, 0], odom[0, 0]), min(cmd[-1, 0], odom[-1, 0]), G)
    if len(t) < 500:
        return None
    cv = cmd[np.searchsorted(cmd[:, 0], t) - 1, 1]
    ov = np.interp(t, odom[:, 0], odom[:, 1])
    gap = np.interp(t, odom[1:, 0], np.diff(odom[:, 0])) > 0.1
    a = np.gradient(mean(ov, 10), G)
    moving = (np.abs(ov) > 0.01) & ~gap
    delay = G * min(range(25), key=lambda s: np.mean((cv[:len(cv) - s] - ov[s:]) ** 2))
    ax = mean(np.interp(t, imu[:, 0], imu[:, 1]), 25)
    still = np.abs(ov) < 1e-3
    ax -= np.median(ax[still]) if still.any() else 0.0
    ok = ~gap
    ok[:30] = ok[-30:] = False
    return a[moving] * np.sign(ov[moving]), np.c_[ax[ok], mean(a, 25)[ok]], delay


def report(results):
    acc = np.concatenate([r[0] for r in results])
    pairs = np.concatenate([r[1] for r in results])
    for name, x in (('speed up', acc[acc > 0]), ('slow down', -acc[acc < 0])):
        print(f'{name:9s} p50 {np.percentile(x, 50):.3f}  p95 {np.percentile(x, 95):.3f}  '
              f'p99 {np.percentile(x, 99):.3f} m/s^2')
    big = np.abs(pairs[:, 1]) > 0.05
    slope = np.polyfit(pairs[big, 1], pairs[big, 0], 1)[0]
    print(f'IMU vs wheels: slope {slope:.2f}, corr {np.corrcoef(pairs[big].T)[0, 1]:.2f} (n {big.sum()})')
    print('cmd_vel -> odom delay: ' + ' '.join(f'{r[2]:.2f}' for r in results) + ' s')
    return slope


def selftest():
    """Synthetic run: odom 0.1 s behind a ramped command, the IMU sees the same acceleration plus noise."""
    rng = np.random.default_rng(0)
    t = np.arange(0, 60, 0.01)
    v = 0.2 * np.clip(np.sin(t / 3), 0, None)
    a = np.gradient(v, 0.01)
    cmd = np.c_[t, v, 0 * t]
    odom = np.c_[t + 0.1, v, 0 * t]
    imu = np.c_[t + 0.1, a + rng.normal(0, 0.1, t.size) + 0.05]
    r = analyze(cmd, odom, imu)
    assert abs(r[2] - 0.1) < 0.021, r[2]
    assert abs(report([r]) - 1.0) < 0.1
    print('selftest ok')


if __name__ == '__main__':
    if sys.argv[1:] == ['--selftest']:
        selftest()
    elif len(sys.argv) < 2:
        sys.exit(__doc__)
    else:
        results = [r for p in sys.argv[1:] if (r := analyze(*read(p.rstrip('/'))))]
        report(results)
