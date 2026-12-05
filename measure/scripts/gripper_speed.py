"""Analysis of run.py gripper_speed: how fast the gripper opens and closes with nothing between the fingers.

Each segment commands fully open -> closed (or back) over 0.1 s, faster than the servo can go, so the motion is the
servo's own profile (dxl_gripper_profile_velocity) and, closing, the current limit at the closed end. From
gripper_left_joint in /joint_states (m, one finger; the pad gap changes twice as fast): delay from the command to 10 %
of the travel, 10-90 % time, the mean speed over it and the peak speed. Run it on a real bag and on a sim bag
(run.py gripper_speed --sim-time) and compare; build_robot.py GRIPPER_DAMPING aims at ~70 mm/s.
    python3 measure/scripts/gripper_speed.py measure/bags/<time>_gripper_speed
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze  # noqa: E402


def segment(s):
    t, q = s['t'], s['q']
    a, b = q[:3].mean(), q[-10:].mean()
    u = (q - a) / (b - a)  # 0 -> 1 along the travel, either direction

    def at(f):  # first crossing of fraction f, linearly interpolated
        k = np.flatnonzero(u >= f)[0]
        return t[k] if k == 0 else np.interp(f, u[k - 1:k + 1], t[k - 1:k + 1])
    t10, t90 = at(0.1), at(0.9)
    v = np.gradient(np.convolve(q, np.ones(3) / 3, 'same'), t)[2:-2]  # 3-sample mean: one encoder tick is 0.02 mm
    return {'travel': b - a, 'delay': t10 - t[0], 't1090': t90 - t10, 'mean': 0.8 * abs(b - a) / (t90 - t10),
            'peak': np.abs(v).max()}


def main(run):
    run = Path(run)
    series = analyze.joint_series(analyze.read_bag(run / 'bag'))['gripper_left_joint']
    rows = {'close': [], 'open': []}
    for seg in json.loads((run / 'segments.json').read_text()):
        if seg['kind'] != 'gspeed':
            continue
        r = segment(analyze.window(series, seg))
        rows['close' if r['travel'] < 0 else 'open'].append(r)
        print(f"{'close' if r['travel'] < 0 else 'open ':5}  travel {r['travel'] * 1e3:+6.1f} mm  delay {r['delay'] * 1e3:4.0f} ms"
              f"  10-90 % {r['t1090'] * 1e3:4.0f} ms  mean {r['mean'] * 1e3:5.1f}  peak {r['peak'] * 1e3:5.1f} mm/s (finger)")
    for name, rs in rows.items():
        if rs:
            m = {k: np.mean([r[k] for r in rs]) for k in rs[0]}
            print(f"{name}: n {len(rs)}, finger mean {m['mean'] * 1e3:.1f} / peak {m['peak'] * 1e3:.1f} mm/s "
                  f"(pad gap x2: {2 * m['mean'] * 1e3:.1f} / {2 * m['peak'] * 1e3:.1f}), 10-90 % {m['t1090'] * 1e3:.0f} ms, "
                  f"delay {m['delay'] * 1e3:.0f} ms")


def check():
    """Synthetic ramp at 70 mm/s from 0.0229 to -0.0030 m after 50 ms at 100 Hz."""
    t = np.arange(0, 1.0, 0.01)
    q = np.clip(0.0229 - 0.07 * np.clip(t - 0.05, 0, None), -0.003, None)
    r = segment({'t': t, 'q': q})
    assert abs(r['mean'] - 0.07) < 1e-3 and abs(r['peak'] - 0.07) < 2e-3, r
    assert abs(r['delay'] - (0.05 + 0.1 * 0.0259 / 0.07)) < 0.01, r
    print('check ok')


if __name__ == '__main__':
    check() if sys.argv[1:] == ['--check'] else main(sys.argv[1])
