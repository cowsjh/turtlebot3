"""D435 colour vs depth on one standing checkerboard, seen square to obliquely (measure/README.md 18, the --floor tilt).

    python3 measure/scripts/board_tilt.py [--poses 'j2,j3,j4;...']   # robot bringup running, board standing ahead
    python3 measure/scripts/board_tilt.py --analyze DIR
    python3 measure/scripts/board_tilt.py --selftest

depth_plane.py --floor found the camera looking ~3 deg less down than the URDF on the table, while the wall seen
square agreed with the URDF to 0.2 deg. Two readings: the depth gets oblique surfaces wrong, or the wrist really turns
differently in the downward poses. The board answers both, needing it neither flat nor exactly upright:
    colour - depth   the board's normal from the colour image (solvePnP on the 9x6 corners) and from the aligned depth
                     inside the same corners, in the same frames. Their angle is the depth's own error at that view
    lean in base     the colour normal moved to base_footprint with the URDF at the measured joints. The board does
                     not move, so its lean must come out the same in every pose; a drift with the pose is the arm or
                     the wrist turning off the URDF
The arm keeps joint2 -1.0, joint3 0.7 and turns joint4 so the camera looks 15-55 deg down (POSES); a pose where the
board is not found (out of view, behind the gripper) is skipped.
"""
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from camera_extrinsics import BOARD_OBJ, PATTERN, board_in_camera, detect, fk, mean_pose  # noqa: E402
from depth_plane import JOINTS, STOW, decode  # noqa: E402

# camera 15 / 25 / 35 / 45 / 55 deg down (URDF; 45.4 at joint4 0.5695 with joint2 -1.0, joint3 0.7)
POSES = [[0.0, -1.0, 0.7, 0.5695 + np.radians(d - 45.4)] for d in (15, 25, 35, 45, 55)]
SETTLE, FRAMES = 2.0, 10


def depth_normal(depth, K, corners):
    """Unit normal (toward the camera) of the depth points inside the board's inner-corner quadrilateral."""
    quad = corners[[0, PATTERN[0] - 1, -1, -PATTERN[0]]].astype(np.int32)
    mask = np.zeros(depth.shape, np.uint8)
    cv2.fillConvexPoly(mask, quad, 1)
    v, u = np.nonzero(mask & (depth > 0))
    z = depth[v, u] * 1e-3
    p = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], axis=1)
    c = p.mean(axis=0)
    n = np.linalg.svd(p - c, full_matrices=False)[2][2]
    return (-n if n @ c > 0 else n), len(z)


def analyse(q, colour, depth, K, D):
    """-> dict or None when the board is not found."""
    Ts, corners = [], None
    for img in colour:
        c = detect(img)
        if c is not None:
            Ts.append(board_in_camera(c, K, D)[0])
            corners = c
    if not Ts:
        return None
    T_board = mean_pose(Ts)
    n_rgb = -T_board[:3, 2]  # board z points away from the camera (solvePnP object frame): flip toward it
    with np.errstate(all='ignore'):
        mean_depth = np.nan_to_num(np.nanmean(np.where(depth > 0, depth.astype(float), np.nan), axis=0))
    n_d, n_pts = depth_normal(mean_depth, K, corners)
    R = fk('camera_color_optical_frame', dict(zip(JOINTS, q)))[:3, :3]
    lean = lambda n: np.degrees(np.arcsin((R @ n)[2]))  # noqa: E731  normal above horizontal: board leaning back
    view = np.degrees(np.arccos(abs(n_rgb[2])))  # angle between the view and the board normal
    # depth vs colour normal: total, and its part about the camera x axis (up / down in the image)
    pitch = np.degrees(np.arctan2(n_d[1], -n_d[2]) - np.arctan2(n_rgb[1], -n_rgb[2]))
    return dict(q=q, frames=len(Ts), view=view, dist=float(T_board[2, 3]),
                angle=float(np.degrees(np.arccos(np.clip(n_d @ n_rgb, -1, 1)))), pitch=float(pitch),
                lean_rgb=float(lean(n_rgb)), lean_depth=float(lean(n_d)), points=n_pts)


def report(rows):
    print(f"{'joint4':>7s} {'n':>3s} {'view°':>6s} {'dist m':>6s} {'depth-colour°':>13s} {'(pitch°)':>9s} "
          f"{'lean colour°':>12s} {'lean depth°':>11s}")
    for r in rows:
        print(f"{r['q'][3]:7.3f} {r['frames']:3d} {r['view']:6.1f} {r['dist']:6.3f} {r['angle']:13.2f} {r['pitch']:+9.2f} "
              f"{r['lean_rgb']:+12.2f} {r['lean_depth']:+11.2f}")
    if len(rows) > 1:
        lc, ld = [r['lean_rgb'] for r in rows], [r['lean_depth'] for r in rows]
        print(f'lean spread over the poses: colour {max(lc) - min(lc):.2f}°, depth {max(ld) - min(ld):.2f}° '
              '(the board did not move: a spread is the arm / wrist off the URDF, or the sensor)')


def record(poses=POSES):
    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node('board_tilt')
    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    got = {'c': [], 'd': [], 'on': False}
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    def keep(key, convert):
        def cb(m):
            got['seen_' + key] = True
            if got['on'] and len(got[key]) < FRAMES:
                got[key].append(convert(m.data))
        return cb

    node.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', keep(
        'c', lambda d: cv2.imdecode(np.frombuffer(bytes(d), np.uint8), cv2.IMREAD_COLOR)), qos)
    # realsense starts the aligned depth only once someone subscribes: wait for its first frame below
    node.create_subscription(CompressedImage, '/camera/aligned_depth_to_color/image_raw/compressedDepth', keep('d', decode),
                             qos)
    node.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: got.update(
        K=np.array(m.k).reshape(3, 3), D=np.array(m.d)), qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', lambda m: 'joint1' in m.name and got.__setitem__(
        'q', [m.position[m.name.index(j)] for j in JOINTS]), 50)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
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

    need = ('K', 'q', 'seen_c', 'seen_d')
    end = time.monotonic() + 30
    while time.monotonic() < end and not all(k in got for k in need):
        rclpy.spin_once(node, timeout_sec=0.1)
    if not all(k in got for k in need):
        sys.exit(f'missing {[k for k in need if k not in got]}: is the bringup up?')
    input(f'{len(poses)} poses, camera looking down at a board standing 0.3-0.45 m ahead (about 1 min). Board and '
          'robot stay put; clear around the arm. Enter ')
    out = Path(__file__).resolve().parents[1] / 'bags' / time.strftime('%Y-%m-%d_%H%M%S_board_tilt')
    out.mkdir(parents=True)
    rows = []
    for i, q_goal in enumerate(poses):
        move(q_goal, 3.0)
        spin(SETTLE)
        got['c'], got['d'], got['on'] = [], [], True
        end = time.monotonic() + 20
        while time.monotonic() < end and (len(got['c']) < FRAMES or len(got['d']) < FRAMES):
            rclpy.spin_once(node, timeout_sec=0.05)
        got['on'] = False
        q = list(got['q'])
        np.savez_compressed(out / f'pose{i}.npz', colour=np.array(got['c']), depth=np.array(got['d']), K=got['K'],
                            D=got['D'], q=q)
        r = analyse(q, got['c'], np.array(got['d']), got['K'], got['D']) if got['c'] and got['d'] else None
        if r is None:
            print(f'joint4 {q[3]:.3f}: board not found, skipped', flush=True)
            continue
        rows.append(r)
        report([r])
    move(STOW, 5.0)
    node.destroy_node()
    rclpy.shutdown()
    print(f'saved {out}')
    report(rows)


def load(path):
    rows = []
    for f in sorted(Path(path).glob('*.npz')):
        d = np.load(f)
        r = analyse(list(d['q']), list(d['colour']), d['depth'], d['K'], d['D'])
        if r is not None:
            rows.append(r)
    return rows


def selftest():
    """A board 0.4 m ahead, rendered (corners and depth) from a camera 35 deg down: colour and depth agree, the lean
    comes back as built (5 deg back)."""
    q = POSES[2]
    T_cam = fk('camera_color_optical_frame', dict(zip(JOINTS, q)))
    K, D = np.array([[606.29, 0, 323.38], [0, 605.92, 240.73], [0, 0, 1]]), np.zeros(5)
    # board frame in base: x along -y base (left to right in the image), y down (-z), z away (+x), leaning back 5 deg
    lean = np.radians(5)
    R = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], float).T
    R = cv2.Rodrigues(np.array([0, lean, 0]))[0] @ R
    T_b = np.eye(4)
    T_b[:3, :3], T_b[:3, 3] = R, T_cam[:3, 3] + [0.4, 0.1, 0] + R @ [-0.1, -0.0625, 0]
    T_b[2, 3] = T_cam[2, 3] - 0.4 * np.tan(np.radians(35))
    T = np.linalg.inv(T_cam) @ T_b
    corners = cv2.projectPoints(BOARD_OBJ, cv2.Rodrigues(T[:3, :3])[0], T[:3, 3], K, D)[0].reshape(-1, 2)
    v, u = np.mgrid[0:480, 0:640]
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)], -1)
    n, p0 = T[:3, 2], T[:3, 3]
    depth = np.round((n @ p0) / (rays @ n) * 1e3).astype(np.uint16)
    T_est, err = board_in_camera(corners, K, D)
    assert err < 0.01 and np.allclose(T_est, T, atol=1e-4), err
    n_d, _ = depth_normal(depth.astype(float), K, corners)
    assert np.degrees(np.arccos(abs(n_d @ T[:3, 2]))) < 0.2
    lean_est = np.degrees(np.arcsin((T_cam[:3, :3] @ -T[:3, 2])[2]))
    assert abs(lean_est - 5.0) < 0.01, lean_est
    print('selftest ok')


if __name__ == '__main__':
    args = sys.argv[1:]
    if '--selftest' in args:
        selftest()
    elif '--analyze' in args:
        report(load(args[args.index('--analyze') + 1]))
    else:
        poses = ([[0.0, *map(float, p.split(','))] for p in args[args.index('--poses') + 1].split(';')]
                 if '--poses' in args else POSES)
        record(poses)
