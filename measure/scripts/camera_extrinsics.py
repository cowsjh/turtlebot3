"""Camera extrinsics: where the wrist D435 sits on link5, from a fixed checkerboard seen by both cameras, against the
URDF (model/waffle.urdf). The Pi camera is the anchor: its URDF pose (the ROBOTIS place; its height, 103 mm, checked
with a rule on 2026-12-03) puts the board in base_footprint.

    python3 measure/scripts/camera_extrinsics.py              # robot bringup running, board fixed 35-45 cm in front
    python3 measure/scripts/camera_extrinsics.py --analyze DIR [DIR ...]   # runs with the board left in place
    python3 measure/scripts/camera_extrinsics.py --plan       # offline: candidate arm poses (needs move_group, mock)
    python3 measure/scripts/camera_extrinsics.py --selftest

Board: 9x6 inner corners, 25 mm squares, standing (top tilted back up to ~20 deg), 35-45 cm in front of the body,
centre ~15-20 cm up, fixed for the whole run; the robot does not move.

1. The Pi camera finds the board; with the URDF Pi camera pose that gives a first board pose in base_footprint.
2. Of the candidate poses (measure/scripts/camera_extrinsics_poses.json: collision-free in MoveIt, and so is the
   straight joint path from HOME to each), the arm visits up to N_POSES from which the D435 should see that board,
   chosen to spread the D435's orientation; it goes HOME -> pose -> HOME each time, waits, and takes a few frames.
3. Each D435 view gives the D435 optical frame in link5 = link5^-1 (URDF, /joint_states) * board (Pi camera) *
   board-in-D435^-1; the mean over the views is the result, their spread the quality check.
The arm's joints are read from the servos, so gear play and sag (about 2 deg at joint3 at stow) are not seen; they show
in the spread (2026-12-03: 4-7 mm, 0.7 deg per view).

Why not hand-eye (OpenCV calibrateHandEye, no anchor): it needs the camera turned about well-spread axes. This arm has
no wrist roll and the gripper fills the middle of the D435 image, so the views that see the whole board span only about
23 x 14 x 1 deg; on 2026-12-03 the five OpenCV methods disagreed by 1-6 cm and put the Pi camera 63 mm too high.
"""
import itertools
import json
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT / 'model/waffle.urdf'
POSES = Path(__file__).with_name('camera_extrinsics_poses.json')
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
HOME = [0.0, 0.0, 0.0, 0.0]  # arm up, link4-5 level forward: between every two poses
PATTERN, SQUARE = (9, 6), 0.025  # inner corners, m
N_POSES, SETTLE, FRAMES = 15, 2.0, 5
# Where the gripper sits in the wrist D435 image (x0, y0, x1, y1 px at 640x480; it turns with the camera): the finger
# reaching up the middle and the gripper body along the bottom (green tape on the finger, 2026-12-03 run: x 237-335,
# y 223-387). A board corner near it is lost, and with one corner gone the whole board is (findChessboardCorners).
GRIPPER_IN_D435 = ((230, 225, 345, 480), (0, 370, 470, 480))
BOARD_OBJ = np.array([[i * SQUARE, j * SQUARE, 0.0] for j in range(PATTERN[1]) for i in range(PATTERN[0])])


# ---- URDF forward kinematics -------------------------------------------------------------------------------
_JOINTS = {j.find('child').get('link'): j for j in ET.parse(URDF).findall('joint')}


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def fk(link, q, root='base_footprint'):
    """4x4 pose of a URDF link in root for joint positions q {name: rad}."""
    T = np.eye(4)
    while link != root:
        j = _JOINTS[link]
        o = j.find('origin')
        A = np.eye(4)
        A[:3, :3] = _rpy(*[float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()])
        A[:3, 3] = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
        if j.get('type') in ('revolute', 'continuous', 'prismatic'):
            axis = np.array([float(v) for v in j.find('axis').get('xyz').split()])
            M = np.eye(4)
            if j.get('type') == 'prismatic':
                M[:3, 3] = axis * q.get(j.get('name'), 0.0)
            else:
                M[:3, :3] = cv2.Rodrigues(axis * q.get(j.get('name'), 0.0))[0]
            A = A @ M
        T = A @ T
        link = j.find('parent').get('link')
    return T


def qd(q):
    return dict(zip(JOINTS, q))


def inv(T):
    R = np.eye(4)
    R[:3, :3] = T[:3, :3].T
    R[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return R


def pose_diff(T, ref):
    """(mm xyz of T - ref in ref's parent frame, deg rotation of ref^-1 T as rpy about ref's own axes)."""
    d = inv(ref) @ T
    r = d[:3, :3]
    rpy = np.degrees([np.arctan2(r[2, 1], r[2, 2]), -np.arcsin(np.clip(r[2, 0], -1, 1)), np.arctan2(r[1, 0], r[0, 0])])
    return (T[:3, 3] - ref[:3, 3]) * 1e3, rpy


# ---- board detection and poses -----------------------------------------------------------------------------
def detect(img):
    """9x6 corners, first one top-left in the image (findChessboardCorners may give them reversed)."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ok, c = cv2.findChessboardCorners(gray, PATTERN, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01))
    c = c.reshape(-1, 2)
    return c[::-1].copy() if c[0].sum() > c[-1].sum() else c


def board_in_camera(corners, K, D):
    ok, rvec, tvec = cv2.solvePnP(BOARD_OBJ, corners, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cv2.Rodrigues(rvec)[0], tvec.ravel()
    err = np.linalg.norm(cv2.projectPoints(BOARD_OBJ, rvec, tvec, K, D)[0].reshape(-1, 2) - corners, axis=1).mean()
    return T, err


def mean_pose(Ts):
    t = np.mean([T[:3, 3] for T in Ts], axis=0)
    u, _, vt = np.linalg.svd(sum(T[:3, :3] for T in Ts))
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = u @ vt, t
    return M


def sees(T_cam, T_board, K, margin=25, d_range=(0.2, 0.7), max_angle=50):
    P = (inv(T_cam) @ T_board @ np.c_[BOARD_OBJ, np.ones(len(BOARD_OBJ))].T)[:3].T
    if (P[:, 2] < d_range[0]).any() or (P[:, 2] > d_range[1]).any():
        return False
    uv = (K @ P.T).T
    uv = uv[:, :2] / uv[:, 2:3]
    if (uv < margin).any() or (uv[:, 0] > 640 - margin).any() or (uv[:, 1] > 480 - margin).any():
        return False
    for x0, y0, x1, y1 in GRIPPER_IN_D435:  # the corners must stay clear of the gripper
        if ((uv[:, 0] > x0 - 5) & (uv[:, 0] < x1 + 5) & (uv[:, 1] > y0 - 5) & (uv[:, 1] < y1 + 5)).any():
            return False
    normal = (inv(T_cam) @ T_board)[:3, 2]
    return np.degrees(np.arccos(abs(normal[2]))) < max_angle


def choose(candidates, T_board, K, n=N_POSES):
    """Candidate poses from which the D435 sees the board (also 1 cm off: the URDF D435 pose misses by ~10-30 px),
    spread over the D435's orientation."""
    shifts = [np.eye(4)] + [np.eye(4) for _ in range(4)]
    for s, d in zip(shifts[1:], ([0.01, 0, 0], [-0.01, 0, 0], [0, 0.01, 0], [0, -0.01, 0])):
        s[:3, 3] = d
    ok = [q for q in candidates
          if all(sees(fk('camera_color_optical_frame', qd(q)), T_board @ s, K) for s in shifts)]
    if len(ok) < 6:
        return ok
    feat = np.array([np.r_[cv2.Rodrigues(fk('camera_color_optical_frame', qd(q))[:3, :3])[0].ravel(),
                           fk('camera_color_optical_frame', qd(q))[:3, 3] * 3] for q in ok])
    sel = [int(np.argmin(np.abs(np.array(ok)).sum(1)))]
    while len(sel) < min(n, len(ok)):
        sel.append(int(np.argmax(np.min(np.linalg.norm(feat[:, None] - feat[sel][None], axis=2), axis=1))))
    return [ok[i] for i in sel]


# ---- solve ------------------------------------------------------------------------------------------------
def solve(views, pi_boards):
    """views: [(link5 pose in base, board pose in D435)]; pi_boards: [board pose in Pi camera]."""
    board = fk('pi_camera_optical_frame', {}) @ mean_pose(pi_boards)
    Xs = [inv(A) @ board @ inv(B) for A, B in views]
    ref = fk('camera_color_optical_frame', {}, root='link5')
    diffs = [pose_diff(X, ref) for X in Xs]
    return {'d435_in_link5': mean_pose(Xs), 'board_in_base': board,
            'spread_mm': np.std([d[0] for d in diffs], axis=0), 'spread_deg': np.std([d[1] for d in diffs], axis=0)}


def report(out):
    ref = fk('camera_color_optical_frame', {}, root='link5')
    dt, dr = pose_diff(out['d435_in_link5'], ref)
    print(f'D435 optical frame in link5, measured - URDF: xyz {np.round(dt, 1)} mm, rpy {np.round(dr, 2)} deg')
    print(f'  per-view spread (sd): xyz {np.round(out["spread_mm"], 1)} mm, rpy {np.round(out["spread_deg"], 2)} deg')
    print(f'  measured xyz {np.round(out["d435_in_link5"][:3, 3] * 1e3, 1)} mm (URDF {np.round(ref[:3, 3] * 1e3, 1)})')


def analyze(*runs):
    """One run, or several with the board and the robot left where they were: their views add up."""
    views, pi_boards, n = [], [], 0
    for run in runs:
        v, p, k = _views(run)
        views, pi_boards, n = views + v, pi_boards + p, n + k
    print(f'{len(views)} of {n} poses with the board in the D435, {len(pi_boards)} Pi camera frames')
    if len(views) < 5 or not pi_boards:
        sys.exit('too few D435 views, or no Pi camera frame with the board')
    out = solve(views, pi_boards)
    report(out)
    return out


def _views(run):
    d = np.load(run / 'data.npz', allow_pickle=True)
    Kd, Dd, Kp, Dp = d['K_d435'], d['D_d435'], d['K_pi'], d['D_pi']
    views, pi_boards = [], []
    for q, imgs in zip(d['q'], d['img_d435']):
        Bs = []
        for buf in imgs:
            c = detect(cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR))
            if c is not None:
                B, err = board_in_camera(c, Kd, Dd)
                if err < 1.0:
                    Bs.append(B)
        if Bs:
            views.append((fk('link5', qd(q)), mean_pose(Bs)))
    for buf in d['img_pi']:
        c = detect(cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR))
        if c is not None:
            pi_boards.append(board_in_camera(c, Kp, Dp)[0])
    return views, pi_boards, len(d['q'])


# ---- run on the robot -------------------------------------------------------------------------------------
def record():
    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node('camera_extrinsics')
    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    last = {}
    node.create_subscription(JointState, '/joint_states', lambda m: 'joint1' in m.name and last.__setitem__(
        'q', [m.position[m.name.index(j)] for j in JOINTS]), 50)
    for cam, base in (('d435', '/camera/color'), ('pi', '/pi_camera')):
        node.create_subscription(CompressedImage, f'{base}/image_raw/compressed' if cam == 'd435'
                                 else '/pi_camera/image_raw/compressed',
                                 lambda m, c=cam: last.__setitem__(c, (time.monotonic(), bytes(m.data))),
                                 qos_profile_sensor_data)
        node.create_subscription(CameraInfo, f'{base}/camera_info',
                                 lambda m, c=cam: last.__setitem__('info_' + c, m), qos_profile_sensor_data)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def frames(cam, n):
        out, seen = [], None
        end = time.monotonic() + 10
        while len(out) < n and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            if cam in last and last[cam][0] != seen:
                seen = last[cam][0]
                out.append(last[cam][1])
        return out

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

    spin(3.0)
    for k in ('q', 'info_d435', 'info_pi'):
        if k not in last:
            sys.exit(f'nothing on {k}: is the bringup up?')
    K = {c: np.array(last['info_' + c].k).reshape(3, 3) for c in ('d435', 'pi')}
    D = {c: np.array(last['info_' + c].d) for c in ('d435', 'pi')}
    start = list(last['q'])
    img_pi = frames('pi', 10)
    pi_boards = []
    for buf in img_pi:
        c = detect(cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR))
        if c is not None:
            pi_boards.append(board_in_camera(c, K['pi'], D['pi'])[0])
    if not pi_boards:
        sys.exit('the Pi camera does not find the 9x6 board: in view, 35-45 cm ahead, standing?')
    T_board = fk('pi_camera_optical_frame', {}) @ mean_pose(pi_boards)
    print(f'board (Pi camera + URDF) at {np.round(T_board[:3, 3] * 1e3)} mm in base_footprint')
    poses = choose(json.loads(POSES.read_text()), T_board, K['d435'])
    if len(poses) < 6:
        sys.exit(f'only {len(poses)} candidate poses see the board from the D435: move it to 35-45 cm, centre')
    input(f'{len(poses)} arm poses, each HOME -> pose -> HOME (about {len(poses) * 9 // 60 + 1} min). The board stays '
          f'fixed, the robot still, a hand near the 12 V switch. Enter to start ')
    qs, imgs = [], []
    move(HOME, 5.0)
    for i, q in enumerate(poses):
        move(q, 3.0)
        spin(SETTLE)
        q_now = list(last['q'])
        imgs.append(frames('d435', FRAMES))
        qs.append(q_now)
        print(f'  {i + 1}/{len(poses)} {np.round(q_now, 3)}: {len(imgs[-1])} frames', flush=True)
        move(HOME, 3.0)
    move(start, 5.0)
    out = ROOT / 'measure/bags' / time.strftime('%Y-%m-%d_%H%M%S_extrinsics')
    out.mkdir(parents=True)
    np.savez(out / 'data.npz', q=np.array(qs), img_d435=np.array(imgs, dtype=object), img_pi=np.array(img_pi, dtype=object),
             K_d435=K['d435'], D_d435=D['d435'], K_pi=K['pi'], D_pi=D['pi'])
    print(f'saved {out}')
    node.destroy_node()
    rclpy.shutdown()
    return out


# ---- offline: candidate poses ------------------------------------------------------------------------------
def plan():
    """Grid poses with the D435 looking ahead and the arm clear of the floor; kept when move_group (mode:=mock, same
    domain) calls the pose and 10 states on the straight joint path from HOME valid."""
    import rclpy
    from moveit_msgs.msg import RobotState
    from moveit_msgs.srv import GetStateValidity
    from sensor_msgs.msg import JointState

    grid = []
    for q in itertools.product(np.arange(-0.7, 0.71, 0.1), np.arange(-0.6, 1.31, 0.1), np.arange(-0.9, 1.31, 0.1),
                               np.arange(-1.4, 1.81, 0.1)):
        q = [round(float(v), 2) for v in q]
        T = fk('camera_color_optical_frame', qd(q))
        ee, l5 = fk('end_effector_link', qd(q))[:3, 3], fk('link5', qd(q))[:3, 3]
        look = T[:3, 2]  # optical z = viewing direction
        if ee[2] > 0.06 and l5[2] > 0.08 and ee[0] < 0.36 and T[0, 3] < 0.36 and look[0] > 0.6 and -0.8 < look[2] < 0.3:
            grid.append(q)
    print(f'{len(grid)} grid poses before MoveIt')
    rclpy.init()
    node = rclpy.create_node('extrinsics_plan')
    client = node.create_client(GetStateValidity, '/check_state_validity')
    if not client.wait_for_service(timeout_sec=20):
        sys.exit('no /check_state_validity: start waffle_bringup robot.launch.py mode:=mock and move_group.launch.py')

    def valid(q):
        r = GetStateValidity.Request(group_name='arm', robot_state=RobotState(joint_state=JointState(
            name=JOINTS, position=[float(v) for v in q])))
        f = client.call_async(r)
        rclpy.spin_until_future_complete(node, f, timeout_sec=5)
        return f.result() is not None and f.result().valid

    grid = [q for q in grid if all(round(v * 10) % 2 == 0 for v in q[1:])]  # every 0.2 rad on joint2-4: enough
    keep = [q for q in grid if all(valid(np.array(HOME) + s * (np.array(q) - HOME)) for s in np.linspace(0.1, 1, 10))]
    POSES.write_text(json.dumps(keep))
    print(f'{len(keep)} poses -> {POSES}')


# ---- self-test ------------------------------------------------------------------------------------------------
def selftest():
    """A known D435 offset from the URDF and a board 0.47 m ahead seen by the URDF Pi camera: synthetic views must give
    the offset back."""
    rng = np.random.default_rng(0)
    X_true = fk('camera_color_optical_frame', {}, root='link5')
    off = np.eye(4)
    off[:3, :3], off[:3, 3] = cv2.Rodrigues(np.radians([1.5, -2.0, 1.0]))[0], [0.004, -0.003, 0.006]
    X_true = X_true @ off
    Pi_true = fk('pi_camera_optical_frame', {})
    tilt = np.radians(15)  # standing, facing the robot, top tilted back
    xb, yb = np.array([0, -1.0, 0]), np.array([-np.sin(tilt), 0, -np.cos(tilt)])  # board right, board down
    T_board = np.eye(4)
    T_board[:3, :3] = np.c_[xb, yb, np.cross(xb, yb)]
    T_board[:3, 3] = np.array([0.47, 0.0, 0.18]) - 4 * SQUARE * xb - 2.5 * SQUARE * yb  # centre 0.47 m ahead
    K = np.array([[606.3, 0, 323.4], [0, 605.9, 240.7], [0, 0, 1]])
    T_board_guess = T_board.copy()
    T_board_guess[:3, 3] += [0.015, -0.01, 0.01]  # as from the Pi camera with the URDF pose: a little off
    views = []
    for q in choose(json.loads(POSES.read_text()), T_board_guess, K):
        A = fk('link5', qd(q))
        B = inv(A @ X_true) @ T_board
        P = (B @ np.c_[BOARD_OBJ, np.ones(54)].T)[:3].T
        if (P[:, 2] < 0.15).any():
            continue
        uv = (K @ P.T).T
        uv = uv[:, :2] / uv[:, 2:3] + rng.normal(0, 0.3, (54, 2))
        if (uv < 0).any() or (uv[:, 0] > 640).any() or (uv[:, 1] > 480).any():
            continue
        Bm, _ = board_in_camera(uv.astype(np.float64), K, np.zeros(5))
        views.append((A, Bm))
        if len(views) == N_POSES:
            break
    assert len(views) >= 6, len(views)
    pi_board = inv(Pi_true) @ T_board
    out = solve(views, [pi_board])
    dt, dr = pose_diff(out['d435_in_link5'], X_true)
    assert np.abs(dt).max() < 1 and np.abs(dr).max() < 0.1, (dt, dr)
    print(f'selftest ok ({len(views)} views)')


if __name__ == '__main__':
    args = sys.argv[1:]
    if '--selftest' in args:
        selftest()
    elif '--plan' in args:
        plan()
    elif '--analyze' in args:
        analyze(*[Path(a) for a in args[args.index('--analyze') + 1:]])
    else:
        analyze(record())
