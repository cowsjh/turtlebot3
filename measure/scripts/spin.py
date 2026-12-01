"""Analysis of run.py spin: the real wheel separation from turns in place against a box face in /scan.

Each segment is still, SPIN_TURNS turns by odom, still. The odom turn (diff_drive_controller, wheel_separation 0.288)
is compared with the real one: whole turns plus the change of the box face's direction in the scan between the two
still windows (a face's direction does not change when the robot only shifts, so drift in place does not count), and
the gyro's integral as a second reference. The separation that would have made odom right is 0.288 x odom / real.
    python3 measure/scripts/spin.py measure/bags/<time>_spin
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze  # noqa: E402

SEPARATION = 0.288  # odom's wheel_separation in runs that did not record it (before 2026-12-01 18:30)
GYRO_CHECK = math.radians(15)  # box and gyro further apart than this: the box face was not matched; skipped
STILL_S = 1.5  # the still windows at both ends of a segment
SECTOR = (math.radians(20), math.radians(160))  # the box on the robot's left
RANGE = (0.12, 1.2)  # m
JUMP = 0.05  # m between neighbouring points: a new object
LINE_RMS = 0.01  # m: points further off a line than this were not one flat face


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def straight(xy):
    """Split a run of points at its corners (split and merge: at the point furthest from the end-to-end chord) until
    each piece lies within LINE_RMS of a line; a box seen across a corner gives its two faces."""
    if len(xy) < 5:
        return [xy]
    d = xy[-1] - xy[0]
    n = np.array([-d[1], d[0]]) / (np.linalg.norm(d) or 1.0)
    off = np.abs((xy - xy[0]) @ n)
    if off.max() <= LINE_RMS:
        return [xy]
    k = int(off.argmax())
    return straight(xy[:k + 1]) + straight(xy[k:])


def normal(xy):
    """Normal direction of a fitted line (pointing at the robot), and the rms off it."""
    c = xy.mean(0)
    _, s, vt = np.linalg.svd(xy - c)
    n = vt[1] if np.dot(vt[1], -c) > 0 else -vt[1]
    return math.atan2(n[1], n[0]), s[1] / math.sqrt(len(xy))


def face_direction(scans, near=None):
    """Normal direction (rad, in base_scan) of the box face over the given scans: per scan the longest straight piece
    of the biggest object in SECTOR, or, with near, the piece facing closest to that direction (after a turn the
    other face of the box can be the longer one). Returns (direction, points, rms off the line)."""
    pts = []
    for m in scans:
        a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
        a = (a + math.pi) % (2 * math.pi) - math.pi
        r = np.array(m.ranges, float)
        k = (a > SECTOR[0]) & (a < SECTOR[1]) & (r > RANGE[0]) & (r < RANGE[1])
        o = np.argsort(a[k])
        xy = np.c_[r[k][o] * np.cos(a[k][o]), r[k][o] * np.sin(a[k][o])]
        if len(xy) < 5:
            continue
        cut = np.where(np.linalg.norm(np.diff(xy, axis=0), axis=1) > JUMP)[0] + 1
        pieces = [q for q in straight(max(np.split(xy, cut), key=len)) if len(q) >= 5]
        if not pieces:
            continue
        if near is None:
            pts.append(max(pieces, key=len))
        else:
            pts.append(min(pieces, key=lambda q: abs(math.remainder(normal(q)[0] - near, 2 * math.pi))))
    if not pts:
        return None, 0, float('nan')
    xy = np.vstack(pts)
    direction, rms = normal(xy)
    return direction, len(xy), rms


def main(run):
    run = Path(run)
    msgs = analyze.read_bag(run / 'bag')
    od = [(t, yaw(m.pose.pose.orientation)) for t, m in msgs['/odom']]
    ot, oy = np.array([t for t, _ in od]), np.unwrap([y for _, y in od])
    it = np.array([t for t, _ in msgs['/imu']])
    gz = np.array([m.angular_velocity.z for _, m in msgs['/imu']])
    scans = msgs.get('/scan', [])
    rows = []
    for s in json.loads((run / 'segments.json').read_text()):
        if s['kind'] != 'spin':
            continue
        a0, a1, b0, b1 = s['start'], s['start'] + STILL_S, s['end'] - STILL_S, s['end']
        odom = np.interp(b0, ot, oy) - np.interp(a1, ot, oy)
        k = (it > a1) & (it < b0)
        gyro = float(np.sum(np.diff(it[k]) * (gz[k][1:] + gz[k][:-1]) / 2)) if k.sum() > 2 else float('nan')
        fa, na, ra = face_direction([m for t, m in scans if a0 < t < a1])
        # after the turn: the face the gyro says it should be (it tells the turn to a few degrees, the box to 0.01)
        near = None if fa is None or math.isnan(gyro) else fa - math.remainder(gyro, 2 * math.pi)
        fb, nb, rb = face_direction([m for t, m in scans if b0 < t < b1], near)
        if fa is None or fb is None or max(ra, rb) > LINE_RMS:
            print(f"spin {math.degrees(s['target']):+5.0f}: skipped, no straight box face in the scan "
                  f"(sector {np.degrees(SECTOR).round().tolist()} deg, {ra * 1e3:.1f}/{rb * 1e3:.1f} mm off the line)")
            continue
        # the scene turns against the robot: the face moves by -(real - whole turns)
        turns = round(odom / (2 * math.pi))
        extra = -math.atan2(math.sin(fb - fa), math.cos(fb - fa))
        real = turns * 2 * math.pi + extra
        if abs(real - gyro) > GYRO_CHECK:
            print(f"spin {math.degrees(s['target']):+5.0f}: skipped, box {math.degrees(real):+.1f} vs gyro "
                  f"{math.degrees(gyro):+.1f} deg (another face or object matched)")
            continue
        separation = s.get('separation') or SEPARATION
        rows.append((odom, real, gyro, separation))
        print(f"spin {math.degrees(s['target']):+5.0f}: odom {math.degrees(odom):+8.2f}  box {math.degrees(real):+8.2f}  "
              f"gyro {math.degrees(gyro):+8.2f} deg | odom/box {odom / real:.4f}  odom/gyro {odom / gyro:.4f} | "
              f"face {na}/{nb} pts, {ra * 1e3:.1f}/{rb * 1e3:.1f} mm off the line")
    if rows:
        o, r, g, sep = (np.array(c) for c in zip(*rows))
        ratio = o / r
        print(f'\nodom / real: mean {ratio.mean():.4f} sd {ratio.std():.4f} (n {len(ratio)}); by the gyro {np.mean(o / g):.4f}')
        print(f'wheel separation odom {sep[0]} x {ratio.mean():.4f} = {np.mean(sep * ratio):.4f} m '
              f'(sd {np.std(sep * ratio) * 1e3:.1f} mm)')
        for sign, name in ((1, 'ccw'), (-1, 'cw')):
            k = np.sign(o) == sign
            if k.any():
                print(f'  {name}: {ratio[k].mean():.4f}')


if __name__ == '__main__':
    main(sys.argv[1])
