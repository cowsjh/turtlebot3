"""D435 depth noise on a wall, robot or sim (measure/README.md 18): the sim's sigma(z) = k * z^2 against the real.

    python3 measure/scripts/depth_plane.py [--frames N] [--sim-time [--targets 1.2,0.9,...]]
    python3 measure/scripts/depth_plane.py --floor [--frames N] [--sim-time]
    python3 measure/scripts/depth_plane.py --analyze DIR
    python3 measure/scripts/depth_plane.py --selftest
        --frames    frames per distance, default 60 (4 s at 15 fps)
        --sim-time  against the Isaac virtual robot (mode:=virtual), a wall prim placed before Play
        --targets   sim only, no prompts: frames where it starts, then it drives at the wall (/cmd_vel) and takes
                    frames at each camera-to-wall distance (m) in turn. Never on the robot (it may stand on a table)
        --floor     camera pose check on the surface the robot stands on (below)
        --analyze   recompute the table from a saved run (measure/bags/<time>_depth_plane/ or <time>_depth_floor/)

The plane is a flat matte wall or board, standing, the robot facing it square. Bringup running with the default
emitter (stereo:=false). At stow the D435 looks down at the floor, so the arm first goes to LOOK (camera level, axis
straight ahead, 0.35 m up) and stays there. The robot never drives (it may stand on a table): for each distance
Enter takes the frames, then move the wall (a board or box standing in front) or carry the robot, and Enter again; q
ends, the arm goes back to stow. The plane must cover the LiDAR (0.14 m up) and the ROI: from 0.35 m up to about
0.45 / 0.52 / 0.62 / 0.75 m at 0.3 / 0.5 / 0.8 / 1.2 m. Suggested 0.3, 0.5, 0.8 m and the wall behind.
The distance comes from the LiDAR: the median /scan range within 3 deg of straight ahead, moved to the D435 colour
optical frame with the URDF (base_scan and the camera at the measured joints; LiDAR range 1-2 mm, measure/README.md).

--floor: where the D435 really is against the URDF, with the surface under the wheels (base_footprint z = 0) as the
reference: no LiDAR. The arm visits FLOOR_POSES: the camera 45 deg down (joint2 + joint3 + joint4 as at stow) with the
arm more and more stretched, then 60 and 75 deg down; at each, the plane fitted to the mean depth image gives the camera's height and its
angle to the surface, against the URDF at the measured joints. A camera mounted off its URDF place shifts both by the
same amount in every pose (the camera points the same way); joint zero offsets shift them by an amount that changes
with the pose (different lever arms). Both models are fitted; the smaller residual says which. Needs about 0.7 m of
flat, matte surface ahead of the robot and no edge in view; the robot on its wheels on that surface.

Listens to /camera/aligned_depth_to_color/image_raw/compressedDepth (PNG, lossless; the raw image is too big for the
Wi-Fi) and its camera_info. ROI: the upper band of the image, clear of the gripper (camera_extrinsics.py
GRIPPER_IN_D435: the finger up the middle from y 225, the body along the bottom); with the camera level it sees the
wall above 0.35 m. Per distance:
    z          median depth in the ROI
    expected   camera to wall from the LiDAR; plane = the fitted plane at the image centre ray, so plane - expected
               is the camera extrinsics, squareness to the wall and depth scale together
    wall       share of the ROI on the wall: median depth within GATE of the LiDAR distance (the rest, past the
               wall's edge, is left out of every figure); under ~50 %, move closer or to a wider wall
    fill       share of the wall pixels' frames with depth (0 = no depth): flicker only, a pixel that is a hole most
               of the time drops out with the gate; the sim has no holes
    temporal   median over pixels of the per-pixel std across frames (pixels valid in >= 80 % of the frames)
    spatial    median over frames of the RMS distance of the ROI points to the plane fitted to them (SVD)
k: least-squares fit of sigma = k z^2 through the origin; temporal per pixel (its mean z) over all poses, spatial per
pose. The sim draws noise per pixel, independent between pixels: spatial > temporal on the robot means noise that
sticks to the image (smoothing, texture), which the sim does not make. The 1 mm depth unit alone gives 0.29 mm
(uniform rounding), which dominates below about 0.3 m in the sim (k 0.0042).
"""
import struct
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from camera_extrinsics import fk  # noqa: E402  (URDF forward kinematics)

TOPIC = '/camera/aligned_depth_to_color/image_raw'
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
STOW = [0.0, -1.7191, 1.2303, 0.7583]  # model/waffle.srdf group_state "stow"
# camera level and straight ahead, 0.35 m up, arm folded close to the body (camera_extrinsics.fk: optical axis (1, 0, 0)
# in base_footprint; the D435 sits 30 deg down on link5, joint4 -0.5236 levels it)
LOOK = [0.0, -1.0, 1.0, -0.5236]
ROI = (slice(40, 216), slice(60, 580))  # rows, cols at 640x480: above the gripper finger (y 225-)
SIM_K = 0.106 / (385.0 * 0.05)  # sim/build_robot.py DEPTH_NOISE (0.08 before 2026-12-05)
SETTLE = 2.0
# --floor: first the camera 45 deg down (joint2 + joint3 + joint4 = stow's 0.2695), arm from stow to stretched; URDF camera
# height 0.29 / 0.32 / 0.35 / 0.38 / 0.39 m, image centre on the surface 0.25-0.47 m ahead of base_footprint; then the
# middle pose with the camera 60 and 75 deg down (a mount shift along the view shows only when the view turns)
FLOOR_POSES = [STOW, [0.0, -1.3, 1.0, 0.5695], [0.0, -1.0, 0.7, 0.5695], [0.0, -0.6, 0.3, 0.5695], [0.0, -0.3, 0.0, 0.5695],
               [0.0, -1.0, 0.7, 0.8295], [0.0, -1.0, 0.7, 1.0895]]
FLOOR_ROI = (slice(100, 216), slice(60, 580))  # nearer than the wall ROI: the surface up to ~0.7 m ahead
GATE = 0.15  # ROI pixels within this share of the LiDAR distance are the wall
AHEAD = np.radians(3.0)  # LiDAR beams within this of straight ahead give the wall distance


def wall_distance(scan, q):
    """Camera (colour optical frame) to the wall straight ahead, m: LiDAR range moved along base_footprint x."""
    T_scan = fk('base_scan', {})
    cam_x = fk('camera_color_optical_frame', dict(zip(JOINTS, q)))[0, 3]
    yaw = np.arctan2(T_scan[1, 0], T_scan[0, 0])  # scan_joint yaw: straight ahead is -yaw in the scan
    a = scan['angle_min'] + scan['increment'] * np.arange(len(scan['ranges']))
    r = np.asarray(scan['ranges'])
    off = np.angle(np.exp(1j * (a + yaw)))  # beam angle in base_footprint, wrapped to -pi..pi
    ok = (np.abs(off) < AHEAD) & np.isfinite(r) & (r > 0.05)
    if not ok.any():
        return float('nan')
    return float(T_scan[0, 3] + np.median(r[ok] * np.cos(off[ok])) - cam_x)


def decode(data):
    """compressedDepth: 12-byte ConfigHeader (int32 format, float depthParam[2]) then a 16-bit PNG in mm."""
    import cv2
    fmt, = struct.unpack('<i', bytes(data[:4]))
    if fmt != 0:
        raise ValueError(f'compressedDepth format {fmt}: expected 16UC1 PNG (0)')
    return cv2.imdecode(np.frombuffer(bytes(data[12:]), np.uint8), cv2.IMREAD_UNCHANGED)


def stats(frames, K, expected=None):
    """frames (n, h, w) uint16 mm -> dict, and the per-pixel (mean z, std) for the temporal fit. With expected (m),
    only ROI pixels within GATE of it count: the wall, not what shows past its edge."""
    z = frames[:, ROI[0], ROI[1]].astype(np.float64) * 1e-3
    if expected is not None:
        med = np.median(z, axis=0)  # holes are 0, so a pixel that is mostly a hole drops out here
        z = np.where(np.abs(med - expected) < GATE * expected, z, np.nan)
    wall = ~np.isnan(z[0])
    z = np.nan_to_num(z)
    valid = z > 0
    keep = valid.mean(axis=0) >= 0.8
    zs = np.where(valid, z, np.nan)
    pix = np.stack([np.nanmean(zs[:, keep], axis=0), np.nanstd(zs[:, keep], axis=0)], axis=1)
    fx, fy, cx, cy = K
    v, u = np.mgrid[ROI]
    xn, yn = (u - cx) / fx, (v - cy) / fy
    spatial, centre = [], []
    for f, ok in zip(z, valid):
        if ok.sum() < 100:
            continue
        p = np.stack([xn[ok] * f[ok], yn[ok] * f[ok], f[ok]], axis=1)
        mean = p.mean(axis=0)
        normal = np.linalg.svd(p - mean, full_matrices=False)[2][2]
        spatial.append(np.sqrt(np.mean(((p - mean) @ normal) ** 2)))
        centre.append(normal @ mean / normal[2])  # the image-centre ray (x = y = 0) meets the plane here
    nan = float('nan')
    return {'z': float(np.nanmedian(zs)) if valid.any() else nan, 'wall': float(wall.mean()),
            'fill': float(valid[:, wall].mean()) if wall.any() else nan,
            'temporal': float(np.median(pix[:, 1])) if len(pix) else nan,
            'spatial': float(np.median(spatial)) if spatial else nan,
            'plane': float(np.median(centre)) if centre else nan}, pix


def fit_k(z, sigma):
    z, sigma = np.asarray(z), np.asarray(sigma)
    ok = np.isfinite(z) & np.isfinite(sigma)
    return float(np.sum(sigma[ok] * z[ok] ** 2) / np.sum(z[ok] ** 4))


def report(runs):
    """runs: [(expected m, frames, K)] -> prints the table and the fitted k."""
    print(f"{'expected':>8s} {'n':>4s} {'z':>6s} {'plane':>6s} {'diff mm':>8s} {'wall %':>7s} {'fill %':>7s} {'temporal mm':>12s} "
          f"{'spatial mm':>11s} {'sim mm':>7s}")
    rows, pixels = [], []
    for expected, frames, K in runs:
        s, pix = stats(frames, K, expected)
        rows.append(s)
        pixels.append(pix)
        print(f"{expected:8.3f} {len(frames):4d} {s['z']:6.3f} {s['plane']:6.3f} {(s['plane'] - expected) * 1e3:+8.1f} "
              f"{s['wall'] * 100:7.1f} {s['fill'] * 100:7.1f} {s['temporal'] * 1e3:12.2f} {s['spatial'] * 1e3:11.2f} "
              f"{SIM_K * s['z'] ** 2 * 1e3:7.2f}" + ('  <- little wall in the ROI: closer, or a wider wall' if not s['wall'] >= 0.5 else ''))
    pix = np.concatenate(pixels)
    if not len(pix):
        return
    print(f"k temporal {fit_k(pix[:, 0], pix[:, 1]):.4f} ({len(pix)} pixels), "
          f"spatial {fit_k([r['z'] for r in rows], [r['spatial'] for r in rows]):.4f} /m "
          f"(sim {SIM_K:.4f}; subpixel = k * fx_IR * baseline = k * 19.25 px m)")


def floor_plane(frames, K):
    """Plane of the mean depth image in the camera frame: unit normal toward the camera and distance (m). Points more
    than 10 mm off a first fit (an object, the edge of the view) are dropped and the plane fitted again."""
    z = frames[:, FLOOR_ROI[0], FLOOR_ROI[1]].astype(np.float64) * 1e-3
    with np.errstate(all='ignore'):
        m = np.nanmean(np.where(z > 0, z, np.nan), axis=0)  # all-hole pixels: nan, dropped below
    v, u = np.mgrid[FLOOR_ROI]
    ok = np.isfinite(m)
    p = np.stack([(u[ok] - K[2]) / K[0] * m[ok], (v[ok] - K[3]) / K[1] * m[ok], m[ok]], axis=1)
    for _ in range(2):
        c = p.mean(axis=0)
        n = np.linalg.svd(p - c, full_matrices=False)[2][2]
        n = -n if n @ c > 0 else n  # toward the camera (the origin)
        res = (p - c) @ n
        p = p[np.abs(res) < 0.01]
    return n, float(-(n @ p.mean(axis=0))), float(np.sqrt(np.mean(res[np.abs(res) < 0.01] ** 2)))


def floor_pose(T):
    """URDF camera height (m) and the surface normal (base z) in the camera frame, for a camera pose T in
    base_footprint."""
    return T[2, 3], T[:3, :3].T @ np.array([0.0, 0.0, 1.0])


def camera_pose(q, mount=(0, 0, 0), dq=(0, 0, 0)):
    """Camera pose in base_footprint at joints q (+ joint2-4 zero offsets dq), its link5 mount moved by mount = (x, z,
    pitch about y) in link5."""
    qq = dict(zip(JOINTS, np.asarray(q) + np.r_[0.0, dq]))
    T5 = fk('link5', qq)
    c, s_ = np.cos(mount[2]), np.sin(mount[2])
    D = np.array([[c, 0, s_, mount[0]], [0, 1, 0, 0], [-s_, 0, c, mount[1]], [0, 0, 0, 1.0]])
    return T5 @ D @ np.linalg.inv(T5) @ fk('camera_color_optical_frame', qq)


def floor_models(runs):
    """runs: [(q, normal, height)] measured. Fits two models of the difference to the URDF and returns
    {name: (params, residual rms per pose [height mm, angle deg])}:
      mount   the camera sits off its URDF place on link5: x, z (m) and pitch (rad) in link5
      joints  joint2-4 zero offsets (rad)"""
    from scipy.optimize import least_squares

    def predict(q, mount=(0, 0, 0), dq=(0, 0, 0)):
        return floor_pose(camera_pose(q, mount, dq))

    def residuals(x, kind):
        r = []
        for q, n, h in runs:
            hp, np_ = predict(q, mount=x if kind == 'mount' else (0, 0, 0), dq=x if kind == 'joints' else (0, 0, 0))
            r += [(h - hp) / 0.001, np.degrees(np.arcsin(np.clip(np.cross(np_, n)[0], -1, 1))) / 0.1]  # mm, 0.1 deg
        return np.array(r)

    out = {}
    for kind in ('mount', 'joints'):
        fit = least_squares(residuals, np.zeros(3), args=(kind,))
        r = fit.fun.reshape(-1, 2) * [1.0, 0.1]
        out[kind] = (fit.x, np.sqrt((r ** 2).mean(axis=0)))
    return out


def floor_report(runs):
    """runs: [(q, frames, K)]: per pose the measured camera height and angle against the URDF, then the two models."""
    print(f"{'pose (joint2 3 4)':>22s} {'URDF h':>7s} {'meas h':>7s} {'diff mm':>8s} {'pitch diff':>10s} "
          f"{'roll diff':>9s} {'rms mm':>6s}")
    fitted = []
    for q, frames, K in runs:
        n, h, rms = floor_plane(frames, K)
        hu, nu = floor_pose(fk('camera_color_optical_frame', dict(zip(JOINTS, q))))
        # angle differences about the camera x axis (pitch: the view up/down) and z axis (roll), deg
        wrap = lambda a: np.degrees(np.angle(np.exp(1j * a)))  # noqa: E731
        pitch = wrap(np.arctan2(n[2], n[1]) - np.arctan2(nu[2], nu[1]))  # < 0: the camera looks less down than the URDF
        roll = wrap(np.arctan2(n[0], n[1]) - np.arctan2(nu[0], nu[1]))
        print(f"{'%+.2f %+.2f %+.2f' % tuple(q[1:]):>22s} {hu:7.3f} {h:7.3f} {(h - hu) * 1e3:+8.1f} {pitch:+9.2f}° "
              f"{roll:+8.2f}° {rms * 1e3:6.2f}")
        fitted.append((q, n, h))
    if len(fitted) < 3:
        return
    for kind, (x, rms) in floor_models(fitted).items():
        what = (f'x {x[0] * 1e3:+.1f} mm, z {x[1] * 1e3:+.1f} mm, pitch {np.degrees(x[2]):+.2f}° in link5'
                if kind == 'mount' else 'joint2 %+.2f°, joint3 %+.2f°, joint4 %+.2f°' % tuple(np.degrees(x)))
        print(f'{kind:7s} model: {what}; residual rms height {rms[0]:.1f} mm, angle {rms[1]:.2f}°')


def capture(n_frames, sim_time, targets=(), floor=False):
    import rclpy
    import rclpy.parameter
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from geometry_msgs.msg import TwistStamped
    from rclpy.action import ActionClient
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, JointState, LaserScan
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node('depth_plane', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)]
                             if sim_time else [])
    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    got = {'frames': [], 'on': False}

    def on_image(msg):
        if got['on'] and len(got['frames']) < n_frames:
            got['frames'].append(decode(msg.data))

    node.create_subscription(CompressedImage, TOPIC + '/compressedDepth', on_image,
                             QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                                        reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(CameraInfo, '/camera/aligned_depth_to_color/camera_info',
                             lambda m: got.__setitem__('K', (m.k[0], m.k[4], m.k[2], m.k[5])), qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', lambda m: got.__setitem__('scan', {
        'angle_min': m.angle_min, 'increment': m.angle_increment, 'ranges': list(m.ranges)}), qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', lambda m: 'joint1' in m.name and got.__setitem__(
        'q', [m.position[m.name.index(j)] for j in JOINTS]), 50)

    def spin(seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def move(q, seconds):
        if not arm.wait_for_server(timeout_sec=20.0):
            sys.exit('no /arm_controller/follow_joint_trajectory: is the bringup up?')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [JointTrajectoryPoint(positions=list(q), velocities=[0.0] * 4, time_from_start=Duration(
            sec=int(seconds), nanosec=int(seconds % 1 * 1e9)))]
        handle = arm.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, handle)
        if not handle.result().accepted:
            sys.exit('trajectory rejected')
        rclpy.spin_until_future_complete(node, handle.result().get_result_async())

    # realsense starts the aligned depth (and its camera_info) only once someone subscribes: give it time
    end = time.monotonic() + 20
    while rclpy.ok() and time.monotonic() < end and not all(k in got for k in ('K', 'q', 'scan')):
        rclpy.spin_once(node, timeout_sec=0.1)
    for k in ('K', 'q') + (() if floor else ('scan',)):
        if k not in got:
            sys.exit(f'nothing on {k}: is the bringup up (D435 depth, /joint_states, /scan)?')
    cmd_vel = node.create_publisher(TwistStamped, '/cmd_vel', 10) if targets else None

    def drive_to(target):
        """Sim only: straight at the wall until the LiDAR puts the camera at target, then stop and settle."""
        while rclpy.ok() and wall_distance(got['scan'], got['q']) > target:
            msg = TwistStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.twist.linear.x = 0.05
            cmd_vel.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.02)
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        cmd_vel.publish(msg)

    if floor:
        input(f'{len(FLOOR_POSES)} arm poses, camera 45 deg down, arm stretching forward (about 1 min). Robot on its '
              'wheels, ~0.7 m of flat surface ahead, clear around the arm. Enter ')
        out = Path(__file__).resolve().parents[1] / 'bags' / time.strftime('%Y-%m-%d_%H%M%S_depth_floor')
        out.mkdir(parents=True)
        runs = []
        for i, q_goal in enumerate(FLOOR_POSES):
            move(q_goal, 3.0)
            spin(SETTLE)
            got['frames'], got['on'] = [], True
            end = time.monotonic() + 30
            while rclpy.ok() and len(got['frames']) < n_frames and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            got['on'] = False
            if not got['frames']:
                sys.exit(f'no frames on {TOPIC}/compressedDepth')
            q = list(got['q'])
            frames = np.stack(got['frames'])
            np.savez_compressed(out / f'pose{i}.npz', frames=frames, K=got['K'], q=q)
            runs.append((q, frames, got['K']))
            floor_report(runs[-1:])
        move(STOW, 5.0)
        node.destroy_node()
        rclpy.shutdown()
        print(f'saved {out}')
        floor_report(runs)
        return
    if not targets:
        input('arm to LOOK (camera level, 0.35 m up): clear around the arm. Enter ')
    move(LOOK, 5.0)
    out = Path(__file__).resolve().parents[1] / 'bags' / time.strftime('%Y-%m-%d_%H%M%S_depth_plane')
    runs = []
    for target in [None, *targets] if targets else iter(lambda: None, 1):  # no targets: prompts until q
        if target is not None:
            drive_to(target)
        elif not targets and input('plane square in front: Enter takes the frames, q ends: ').strip().lower() == 'q':
            break
        spin(SETTLE)
        dist = wall_distance(got['scan'], got['q'])
        print(f'LiDAR: camera to wall {dist:.3f} m', flush=True)
        got['frames'], got['on'] = [], True
        end = time.monotonic() + 30
        while rclpy.ok() and len(got['frames']) < n_frames and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        got['on'] = False
        if not got['frames']:
            sys.exit(f'no frames on {TOPIC}/compressedDepth')
        frames = np.stack(got['frames'])
        out.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(out / f'{dist:.3f}.npz', frames=frames, K=got['K'], q=list(got['q']), expected=dist)
        runs.append((dist, frames, got['K']))
        report(runs[-1:])
    move(STOW, 5.0)
    node.destroy_node()
    rclpy.shutdown()
    if runs:
        print(f'saved {out}')
        report(runs)


def load(path):
    runs = []
    for f in sorted(Path(path).glob('*.npz')):
        d = np.load(f)
        runs.append((float(d['expected']), d['frames'], tuple(d['K'])))
    return runs


def selftest():
    """A plane tilted in the image with sigma = k z^2 noise, rounded to mm like the camera: k and the plane come back."""
    rng = np.random.default_rng(0)
    K = (606.29, 605.92, 323.38, 240.73)
    v, u = np.mgrid[0:480, 0:640]
    yn = (v - K[3]) / K[1]
    k, runs = 0.01, []
    for z0 in (0.3, 0.5, 0.8):
        z = z0 / (1 + 0.8 * yn)  # plane z = z0 - 0.8 y: farther toward the top of the image, a wall seen a little off square
        frames = np.round((z + rng.normal(0, 1, (30, 480, 640)) * k * z ** 2) * 1e3).astype(np.uint16)
        frames[:, 100:120, 300:320] = 0  # a hole in the ROI
        s, _ = stats(frames, K)
        assert abs(s['plane'] - z0) < 1e-3, s
        assert abs(s['fill'] - (1 - 400 / (176 * 520))) < 1e-9, s
        runs.append((z0, frames, K))
    pix = np.concatenate([stats(f, K)[1] for _, f, K in runs])
    assert abs(fit_k(pix[:, 0], pix[:, 1]) - k) < 0.05 * k, fit_k(pix[:, 0], pix[:, 1])
    # a wall 1 m ahead of the LiDAR, beams every 1 deg from 0 (ROBOTIS LDS: angle 0 = ahead, CCW)
    a = np.radians(np.arange(360.0))
    yaw = np.arctan2(*fk('base_scan', {})[[1, 0], 0])
    ranges = np.where(np.cos(a + yaw) > 0.5, 1.0 / np.maximum(np.cos(a + yaw), 1e-9), 0.0)
    d = wall_distance({'angle_min': 0.0, 'increment': np.radians(1.0), 'ranges': ranges}, LOOK)
    cam_x, scan_x = fk('camera_color_optical_frame', dict(zip(JOINTS, LOOK)))[0, 3], fk('base_scan', {})[0, 3]
    assert abs(d - (1.0 + scan_x - cam_x)) < 1e-6, d
    # --floor: depth images of the surface from a camera 6 mm forward, 2 mm down and 0.5 deg pitched on link5 (mount
    # error): the mount model gives it back and fits better than joint offsets; and the other way round
    def floor_frames(q, mount=(0, 0, 0), dq=(0, 0, 0)):
        T = camera_pose(q, mount, dq)
        rays = np.stack([(u - K[0 + 2]) / K[0], (v - K[3]) / K[1], np.ones_like(u, dtype=float)], -1)
        down = rays @ T[:3, :3].T
        depth = np.where(down[..., 2] < 0, -T[2, 3] / np.minimum(down[..., 2], -1e-9), 0.0)
        return np.round(depth[None] * 1e3 + rng.normal(0, 1, (5, 480, 640))).astype(np.uint16)

    u, v = np.meshgrid(np.arange(640), np.arange(480))
    for truth in ({'mount': (0.006, -0.002, np.radians(0.5))}, {'dq': np.radians([1.0, -0.5, 0.3])}):
        fits = floor_models([(q, *floor_plane(floor_frames(q, **truth), K)[:2]) for q in FLOOR_POSES])
        kind = next(iter(truth))
        kind = 'joints' if kind == 'dq' else kind
        other = 'mount' if kind == 'joints' else 'joints'
        tol = [0.001, 0.001, np.radians(0.1)] if kind == 'mount' else np.radians(0.1)
        assert np.allclose(fits[kind][0], next(iter(truth.values())), atol=tol), fits
        assert fits[kind][1][0] < 0.5 and fits[other][1][0] > fits[kind][1][0], fits
        print(kind, {k: np.round(v[1], 2) for k, v in fits.items()})
    print('selftest ok')


if __name__ == '__main__':
    args = sys.argv[1:]
    if '--selftest' in args:
        selftest()
    elif '--analyze' in args:
        path = Path(args[args.index('--analyze') + 1])
        if path.name.endswith('_depth_floor'):
            floor_report([(list(d['q']), d['frames'], tuple(d['K'])) for d in map(np.load, sorted(path.glob('*.npz')))])
        else:
            report(load(path))
    else:
        frames = int(args[args.index('--frames') + 1]) if '--frames' in args else 60
        targets = [float(t) for t in args[args.index('--targets') + 1].split(',')] if '--targets' in args else []
        if targets and '--sim-time' not in args:
            sys.exit('--targets drives the robot: sim only (--sim-time)')
        capture(frames, '--sim-time' in args, targets, floor='--floor' in args)
