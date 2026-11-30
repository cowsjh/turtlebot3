"""Wheel tracking from a run.py wheel_full bag (wheels off the floor): per cmd_vel profile, the wheel speeds the
diff_drive_controller asks for (from /cmd_vel and its kinematics) against /joint_states. Steps: delay to half speed
from the cmd_vel stamp, 10-90 % rise, overshoot, steady ratio and ripple, stop delay. Ramps and sines: the delay that
best aligns them, gain, rms error. Long run: ratio and its drift, left/right, odom against the commanded integral.
    python3 measure/scripts/wheel_full.py measure/bags/<run>_wheel_full
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze  # noqa: E402

R, SEP = 0.0325, 0.288  # controllers.yaml: the diff_drive_controller's kinematics (cmd_vel -> wheel speed, odom)


def main(run):
    run = Path(run)
    m = analyze.read_bag(run / 'bag')
    J = analyze.joint_series(m)
    cmd = sorted((analyze.stamp(x), x.twist.linear.x, x.twist.angular.z) for _, x in m['/cmd_vel'])
    ct, cv, cw = (np.array(c) for c in zip(*cmd))
    out = []
    for seg in json.loads((run / 'segments.json').read_text()):
        if seg['kind'] != 'wcmd':
            continue
        k = (ct >= seg['start']) & (ct <= seg['end'])
        t_c, v_c, w_c = ct[k], cv[k], cw[k]
        row = {'name': seg['name']}
        for side, sgn in (('left', -1), ('right', 1)):
            w = analyze.window(J[f'wheel_{side}_joint'], seg)
            t, vel = w['t'], w['v']
            want_c = (v_c + sgn * w_c * SEP / 2) / R  # wheel speed asked, at the cmd stamps
            want = np.interp(t, t_c, want_c, left=0.0, right=0.0)
            name = seg['name']
            if name.startswith('step'):
                on = want_c != 0
                i_on = int(np.argmax(on))
                i_off = i_on + int(np.argmax(~on[i_on:])) - 1 if (~on[i_on:]).any() else len(on) - 1
                t_on, t_off, target = t_c[i_on], t_c[i_off], want_c[i_on]  # first command and the last before the first zero
                s = np.sign(target)
                up = (t >= t_on) & (t <= t_off)
                cross = lambda frac, mask=up: next((ti for ti, vi in zip(t[mask], vel[mask]) if s * vi >= frac * abs(target)), None)  # noqa: E731
                half, t10, t90 = cross(0.5), cross(0.1), cross(0.9)
                hold = (t > t_off - 1.0) & (t <= t_off)
                down = t > t_off
                stop = next((ti for ti, vi in zip(t[down], vel[down]) if s * vi <= 0.5 * abs(target)), None)
                row[side] = {'target': target, 'delay_ms': (half - t_on) * 1e3 if half else None,
                             'rise_ms': (t90 - t10) * 1e3 if t10 and t90 else None,
                             'overshoot_pct': (s * vel[up].max() / abs(target) - 1) * 100 if s > 0 else (s * vel[up].min() / abs(target) - 1) * 100,
                             'ratio': float(vel[hold].mean() / target), 'ripple_pct': float(vel[hold].std() / abs(target) * 100),
                             'stop_ms': (stop - t_off) * 1e3 if stop else None}
            else:  # best alignment delay over 0-300 ms, then gain and rms
                best = None
                for d in np.arange(0.0, 0.301, 0.005):
                    wd = np.interp(t - d, t_c, want_c, left=0.0, right=0.0)
                    e = np.sqrt(np.mean((vel - wd) ** 2))
                    if best is None or e < best[0]:
                        best = (e, d, wd)
                e, d, wd = best
                act = np.abs(wd) > 0.2 * np.abs(want_c).max()
                gain = float(np.sum(vel[act] * wd[act]) / np.sum(wd[act] ** 2))
                row[side] = {'delay_ms': d * 1e3, 'gain': gain, 'rms_rad_s': float(e),
                             'rms_pct': float(e / np.abs(want_c).max() * 100)}
                if name.startswith('long'):
                    hold = (t > t_c[0] + 2) & (t < t_c[want_c != 0][-1])
                    q = vel[hold] / want_c[want_c != 0][0]
                    half = len(q) // 2
                    row[side].update(ratio=float(q.mean()), ripple_pct=float(q.std() * 100),
                                     drift_pct=float((q[half:].mean() - q[:half].mean()) * 100),
                                     turns=float((w['q'][-1] - w['q'][0]) / (2 * np.pi)),
                                     asked_turns=float(np.trapz(want_c, t_c) / (2 * np.pi)))
        out.append(row)
    for r in out:
        print(r['name'])
        for side in ('left', 'right'):
            print('   ', side, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in r[side].items()})
    (run / 'wheel_full.json').write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
