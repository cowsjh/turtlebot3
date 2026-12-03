"""Camera capture delay: how long before its stamp a frame was really taken, from the arm moving in the picture.

    python3 measure/scripts/camera_capture_delay.py --color red     # robot bringup running, 40 cm clear in front
    python3 measure/scripts/camera_capture_delay.py --analyze DIR --color red   # again on a saved run
    python3 measure/scripts/camera_capture_delay.py --selftest

The arm goes to POSE (stretched forward, the gripper about 22 cm in front of the Pi camera, upper part of its image)
and swings joint1 as a sine (AMPLITUDE, FREQUENCY, DURATION), then goes back where it started. A coloured tape on the
gripper is tracked in the Pi camera image; its image x against joint1 from /joint_states, shifted in time, fits best
at one delay: the time from the scene to the frame's stamp. The wrist D435 turns with joint1, so its whole picture
slides; that slide against joint1 gives the D435's delay, a check of the method (its stamp is the sensor frame time,
so it should come out small). Only stamps are used, so the Wi-Fi does not enter.

Pi camera image delay for the sim = this capture delay + the stamp -> arrival delay of camera_latency.py.
/joint_states stamps the board read; the servo position it carries is up to one 10 ms read cycle old.
Raw data (stamps, JPEG frames, joint1) goes to measure/bags/<time>_capture_delay/ for --analyze.
"""
import sys
import time
from pathlib import Path

import cv2
import numpy as np

POSE = [0.0, 1.2, -0.85, -0.2]  # joint1-4 rad: gripper ~0.29 m forward, 0.16 m up (URDF FK), inside both cameras' view
AMPLITUDE, FREQUENCY, DURATION, RAMP = 0.25, 0.3, 60.0, 3.0  # rad, Hz, s, s (amplitude ramp at both ends)
DELAYS = np.arange(-0.05, 0.25, 0.001)  # s, candidates
COLORS = {'red': [((0, 120, 80), (10, 255, 255)), ((170, 120, 80), (180, 255, 255))],  # OpenCV HSV
          'green': [((40, 80, 60), (85, 255, 255))], 'blue': [((95, 120, 60), (130, 255, 255))],
          'yellow': [((20, 120, 100), (35, 255, 255))], 'orange': [((10, 140, 100), (20, 255, 255))],
          'pink': [((145, 80, 100), (170, 255, 255))]}
TOPICS = {'pi': '/pi_camera/image_raw/compressed', 'd435': '/camera/color/image_raw/compressed'}


def joint1_at(t_js, q_js, t):
    return np.interp(t, t_js, q_js, left=np.nan, right=np.nan)


def best_delay(t_img, x_img, t_js, q_js):
    """Delay d minimizing the residual of x = a + b * q1(t - d) (straight-line fit per candidate)."""
    scores = []
    for d in DELAYS:
        q = joint1_at(t_js, q_js, t_img - d)
        ok = np.isfinite(q) & np.isfinite(x_img)
        if ok.sum() < 20:
            scores.append(np.inf)
            continue
        a = np.vstack([np.ones(ok.sum()), q[ok]]).T
        coef, *_ = np.linalg.lstsq(a, x_img[ok], rcond=None)
        scores.append(np.sqrt(np.mean((a @ coef - x_img[ok]) ** 2)))
    i = int(np.argmin(scores))
    return DELAYS[i], scores[i], int(np.sum(np.isfinite(x_img)))


def best_delay_steps(t_img, x_img, t_js, q_js, max_step=80):
    """Same on frame-to-frame steps, dx = b * dq1(t - d), for a tracker that sums steps (dark_x, slide_x): its summed
    error drifts and would spoil a fit on the position itself. Steps over max_step px are tracking slips and dropped."""
    dx, scores = np.diff(x_img), []
    for d in DELAYS:
        dq = np.diff(joint1_at(t_js, q_js, t_img - d))
        ok = np.isfinite(dx) & np.isfinite(dq) & (np.abs(dx) < max_step)
        if ok.sum() < 20:
            scores.append(np.inf)
            continue
        b = np.dot(dq[ok], dx[ok]) / np.dot(dq[ok], dq[ok])
        scores.append(np.sqrt(np.mean((b * dq[ok] - dx[ok]) ** 2)))
    i = int(np.argmin(scores))
    return DELAYS[i], scores[i], len(x_img)


def tape_x(jpegs, color):
    """Image x of the tape colour per frame: the mean x of all its blobs of 30 px or more (tape on several faces of the
    gripper moves as one; the largest blob alone would jump between them), nan where none."""
    xs = []
    for buf in jpegs:
        hsv = cv2.cvtColor(cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2HSV)
        mask = sum(cv2.inRange(hsv, lo, hi) for lo, hi in COLORS[color])
        n, _, stats, centroids = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
        big = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= 30]
        xs.append(np.average(centroids[big, 0], weights=stats[big, cv2.CC_STAT_AREA]) if big else np.nan)
    return np.array(xs)


def dark_x(jpegs, rows=(0.3, 0.7), v_max=60, max_step=60):
    """Cumulative horizontal shift of the dark gripper (no tape needed): the column profile of dark pixels in the middle
    band, matched frame to frame by cross-correlation (sub-pixel by a parabola). The gripper may run off the image edge;
    the part still in view carries the shift."""
    prev, out, total = None, [], 0.0
    for buf in jpegs:
        hsv = cv2.cvtColor(cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2HSV)
        h = hsv.shape[0]
        prof = (hsv[int(h * rows[0]):int(h * rows[1]), :, 2] < v_max).sum(0).astype(float)
        if prev is not None and prev.any() and prof.any():
            a, b = prev - prev.mean(), prof - prof.mean()
            lags = np.arange(-max_step, max_step + 1)
            c = np.array([np.dot(a[max(0, -k):len(a) - max(0, k)], b[max(0, k):len(b) - max(0, -k)]) for k in lags])
            i = int(np.argmax(c))
            frac = 0.0
            if 0 < i < len(c) - 1 and (c[i - 1] - 2 * c[i] + c[i + 1]) != 0:
                frac = 0.5 * (c[i - 1] - c[i + 1]) / (c[i - 1] - 2 * c[i] + c[i + 1])
            total += lags[i] + frac
        out.append(total)
        prev = prof
    return np.array(out)


def slide_x(jpegs):
    """Cumulative horizontal slide of the picture (phase correlation of consecutive frames), px. Upper 40 % only: the
    gripper and its tape sit in the lower middle and turn with the camera, so they do not slide."""
    prev, out, total = None, [], 0.0
    window = None
    for buf in jpegs:
        gray = np.float32(cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_GRAYSCALE))
        gray = gray[:int(gray.shape[0] * 0.4)]
        if window is None:
            window = cv2.createHanningWindow(gray.shape[::-1], cv2.CV_32F)
        if prev is not None:
            total += cv2.phaseCorrelate(prev, gray, window)[0][0]
        out.append(total)
        prev = gray
    return np.array(out)


def analyze(run, color):
    data = np.load(run / 'data.npz', allow_pickle=True)
    t_js, q_js = data['t_js'], data['q_js']
    result = {}
    if color and len(data['t_pi']):
        if color == 'dark':
            result['pi'] = best_delay_steps(data['t_pi'], dark_x(data['img_pi']), t_js, q_js)
        else:
            result['pi'] = best_delay(data['t_pi'], tape_x(data['img_pi'], color), t_js, q_js)
    if len(data['t_d435']):
        result['d435'] = best_delay_steps(data['t_d435'], slide_x(data['img_d435']), t_js, q_js)
    for cam, (d, rms, n) in result.items():
        print(f'{cam:5s} capture delay {d * 1e3:6.1f} ms  (fit rms {rms:.1f} px{"/frame" if cam == "d435" or color == "dark" else ""}'
              f', {n} frames)')
    if 'pi' in result:
        print(f"sim pi_camera latency = {result['pi'][0] * 1e3:.0f} ms + the stamp -> arrival delay "
              f"(camera_latency.py, +14 ms on 2026-12-03)")
    return result


def record(color):
    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, JointState
    from trajectory_msgs.msg import JointTrajectoryPoint

    joints = ['joint1', 'joint2', 'joint3', 'joint4']
    rclpy.init()
    node = rclpy.create_node('camera_capture_delay')
    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    js, imgs, recording = [], {k: [] for k in TOPICS}, [False]

    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_js(msg):
        if 'joint1' in msg.name:
            js.append((stamp(msg), [msg.position[msg.name.index(j)] for j in joints]))

    node.create_subscription(JointState, '/joint_states', on_js, 50)
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    for cam, topic in TOPICS.items():
        node.create_subscription(CompressedImage, topic,
                                 lambda m, c=cam: recording[0] and imgs[c].append((stamp(m), bytes(m.data))), qos)

    def move(points):
        if not arm.wait_for_server(timeout_sec=20.0):
            sys.exit('no /arm_controller/follow_joint_trajectory: is the bringup up?')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        goal.trajectory.points = [JointTrajectoryPoint(positions=list(q), velocities=list(v),
                                                       time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9)))
                                  for q, v, t in points]
        handle = arm.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, handle)
        if not handle.result().accepted:
            sys.exit('trajectory rejected')
        rclpy.spin_until_future_complete(node, handle.result().get_result_async())

    end = time.monotonic() + 10
    while not js and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not js:
        sys.exit('no /joint_states')
    start = js[-1][1]
    input(f'arm to {POSE} (stretched forward), then joint1 +-{AMPLITUDE} rad at {FREQUENCY} Hz for {DURATION:.0f} s.\n'
          f'{color} tape on the gripper, 40 cm clear in front, a hand near the 12 V switch. Enter to start ')
    move([(POSE, [0.0] * 4, 5.0)])
    recording[0] = True
    points, dt = [], 0.05
    for k in range(1, int(DURATION / dt) + 1):
        t = k * dt
        ramp = min(t / RAMP, 1.0, (DURATION - t) / RAMP)
        w = 2 * np.pi * FREQUENCY
        q1 = AMPLITUDE * ramp * np.sin(w * t)
        v1 = AMPLITUDE * ramp * w * np.cos(w * t)
        points.append(([q1] + POSE[1:], [v1, 0.0, 0.0, 0.0], t))
    points[-1] = (POSE, [0.0] * 4, DURATION)
    move(points)
    recording[0] = False
    move([(start, [0.0] * 4, 5.0)])
    out = Path(__file__).resolve().parents[1] / 'bags' / time.strftime('%Y-%m-%d_%H%M%S_capture_delay')
    out.mkdir(parents=True)
    t_js = np.array([t for t, _ in js])
    np.savez(out / 'data.npz', t_js=t_js, q_js=np.array([q[0] for _, q in js]),
             **{f't_{c}': np.array([t for t, _ in imgs[c]]) for c in TOPICS},
             **{f'img_{c}': np.array([b for _, b in imgs[c]], dtype=object) for c in TOPICS})
    print(f'saved {out} ({len(imgs["pi"])} Pi camera, {len(imgs["d435"])} D435 frames)')
    node.destroy_node()
    rclpy.shutdown()
    return out


def selftest():
    """A synthetic run with known delays: the tape moves with joint1 70 ms late, the D435 picture 15 ms late."""
    rng = np.random.default_rng(0)
    t_js = np.arange(0, 30, 0.01)
    q_js = AMPLITUDE * np.sin(2 * np.pi * FREQUENCY * t_js)
    t_img = np.arange(0.5, 29.5, 1 / 15) + rng.uniform(0, 0.005, 435)
    x = 320 + 800 * AMPLITUDE * np.sin(2 * np.pi * FREQUENCY * (t_img - 0.070)) + rng.normal(0, 2, t_img.size)
    d, _, _ = best_delay(t_img, x, t_js, q_js)
    assert abs(d - 0.070) <= 0.003, d
    x[::7] = np.nan  # frames without the tape
    d, _, _ = best_delay(t_img, x, t_js, q_js)
    assert abs(d - 0.070) <= 0.003, d
    x = -600 * AMPLITUDE * np.sin(2 * np.pi * FREQUENCY * (t_img - 0.015))  # D435 slide, opposite sign
    d, _, _ = best_delay(t_img, x, t_js, q_js)
    assert abs(d - 0.015) <= 0.003, d
    x = x + np.cumsum(rng.normal(0, 1.5, t_img.size))  # summed steps drift: fit the steps
    d, _, _ = best_delay_steps(t_img, x, t_js, q_js)
    assert abs(d - 0.015) <= 0.008, d  # steps are noisier than positions
    print('selftest ok')


if __name__ == '__main__':
    args = sys.argv[1:]
    color = args[args.index('--color') + 1] if '--color' in args else None
    if color and color not in COLORS and color != 'dark':
        sys.exit(f'--color one of {sorted(COLORS)}, or dark (track the black gripper itself, no tape)')
    if '--selftest' in args:
        selftest()
    elif '--analyze' in args:
        analyze(Path(args[args.index('--analyze') + 1]), color)
    else:
        if not color:
            sys.exit('--color: the tape colour on the gripper')
        analyze(record(color), color)
