"""Results of one run.py run (arm or wheel): reads <run>/bag and <run>/segments.json, prints every item and writes <run>/summary.json.
    python3 measure/scripts/analyze.py measure/bags/<yyyy-mm-dd_HHMMSS>_run
    python3 measure/scripts/analyze.py --check      # self-test of the friction fit on synthetic data
Currents are A (the servo's Present Current); torques use KT below.
"""
import json
import sys
import warnings
from pathlib import Path

import numpy as np

warnings.filterwarnings('ignore', 'Use read_next_ext', DeprecationWarning)
KT = 1.78  # Nm/A, XM430-W350 stall 4.1 Nm / 2.3 A at 12 V (approximate at low current)
TICK = 2 * np.pi / 4096  # rad
WHEEL_RADIUS, WHEEL_SEPARATION = 0.033, 0.287  # the firmware's values (cmd_vel -> wheel speed)
def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path)), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    msgs = {}
    while reader.has_next():
        topic, data, received = reader.read_next()
        msgs.setdefault(topic, []).append((received * 1e-9, deserialize_message(data, types[topic])))
    return msgs


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def joint_series(msgs):
    """{joint: dict(t, recv, q, v, i)} from /joint_states, by name (the array order is not fixed)."""
    rows = msgs['/joint_states']
    names = list(rows[0][1].name)
    t = np.array([stamp(m) for _, m in rows])
    recv = np.array([r for r, _ in rows])
    out = {}
    for k, name in enumerate(names):
        out[name] = {'t': t, 'recv': recv,
                     'q': np.array([m.position[k] for _, m in rows]),
                     'v': np.array([m.velocity[k] for _, m in rows]),
                     'i': np.array([m.effort[k] for _, m in rows])}
    return out


def window(series, seg, pad=0.0):
    keep = (series['t'] >= seg['start'] - pad) & (series['t'] <= seg['end'] + pad)
    return {k: v[keep] for k, v in series.items()}


def friction(q, v, i, speed, bin_rad=0.02):
    """Mean F = Kt (I+ - I-) / 2 over the angle bins both directions cover at steady speed, and max |tau_g|."""
    steady = np.abs(np.abs(v) - speed) < 0.3 * speed
    f, g = [], []
    for edge in np.arange(q.min(), q.max(), bin_rad):
        inside = steady & (q >= edge) & (q < edge + bin_rad)
        up, down = i[inside & (v > 0)], i[inside & (v < 0)]
        if len(up) and len(down):
            f.append(KT * (up.mean() - down.mean()) / 2)
            g.append(KT * (up.mean() + down.mean()) / 2)
    if not f:
        return None
    return {'F_Nm': float(np.mean(f)), 'F_sd': float(np.std(f)), 'bins': len(f), 'gravity_max_Nm': float(np.max(np.abs(g)))}


def fit(by_speed):
    """tau_c, b from F at two speeds: F(w) = tau_c + b w."""
    (w1, f1), (w2, f2) = sorted(by_speed.items())[:2]
    b = (f2 - f1) / (w2 - w1)
    return {'tau_c_Nm': f1 - b * w1, 'b_Nms_per_rad': b}


def step_response(s, seg):
    """Delay from the command to the first 2-tick move; overshoot (fraction of the travel) and 2 % settling time
    measured against the final resting value, since gravity leaves a steady error to the target."""
    q0, target = s['q'][0], seg['target']
    final = s['q'][-5:].mean()
    travel = final - q0
    t0 = seg['start']
    moved = np.nonzero(np.abs(s['q'] - q0) > 2 * TICK)[0]
    band = max(2 * TICK, 0.02 * abs(travel))
    outside = np.nonzero(np.abs(s['q'] - final) > band)[0]
    return {
        'delay_s': float(s['t'][moved[0]] - t0) if len(moved) else None,
        'overshoot': float(max(0.0, np.max((s['q'] - final) * np.sign(travel))) / abs(travel)) if travel else 0.0,
        'peak_s': float(s['t'][np.argmax((s['q'] - q0) * np.sign(travel))] - t0),
        'settle_s': float(s['t'][outside[-1] + 1] - t0) if len(outside) else 0.0,
        'final_error_deg': float(np.degrees(final - target)),
    }


def bus_period(series, segments):
    """Median time between changes of the reported position while a joint sweeps. The joint_states period means the
    board refreshes at least as often as it is read."""
    gaps = []
    for seg in segments:
        s = window(series[seg['joint']], seg)
        moving = np.abs(s['v']) > 0.5 * seg['speed']
        changed = np.nonzero(np.diff(s['q']) != 0)[0] + 1
        changed = changed[moving[changed]]
        gaps += list(np.diff(s['t'][changed]))
    return float(np.median(gaps)) if gaps else None


def analyze(run):
    run = Path(run)
    segments = json.loads((run / 'segments.json').read_text())
    msgs = read_bag(run / 'bag')
    joints = joint_series(msgs)
    summary = {}

    js = joints['joint1']
    dt = np.diff(js['t'])
    summary['joint_states'] = {'period_median_s': float(np.median(dt)), 'period_p99_s': float(np.percentile(dt, 99)),
                               'stamp_to_receive_median_s': float(np.median(js['recv'] - js['t']))}
    sweeps = [s for s in segments if s['kind'] == 'sweep']
    summary['bus_period_s'] = bus_period(joints, sweeps)

    still = next(s for s in segments if s['kind'] == 'still')
    summary['stow'] = {}
    for name, target in zip(['joint1', 'joint2', 'joint3', 'joint4'], still['target'] or []):
        s = window(joints[name], still)
        summary['stow'][name] = {'error_deg': float(np.degrees(s['q'].mean() - target)),
                                 'error_ticks': float((s['q'].mean() - target) / TICK),
                                 'current_A': float(s['i'].mean())}
    if '/imu' in msgs:
        imu = [(stamp(m), m) for _, m in msgs['/imu']]
        imu = [m for t, m in imu if still['start'] <= t <= still['end']]
        gyro = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in imu])
        acc = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for m in imu])
        summary['imu_still'] = {'samples': len(imu), 'gyro_bias_rad_s': gyro.mean(0).tolist(),
                                'gyro_sd_rad_s': gyro.std(0).tolist(), 'acc_norm_mean': float(np.linalg.norm(acc, axis=1).mean()),
                                'acc_sd': acc.std(0).tolist()}

    if '/imu' in msgs:
        # base vibration per segment: IMU acceleration minus its 0.25 s moving average, largest magnitude
        t_imu = np.array([stamp(m) for _, m in msgs['/imu']])
        acc = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for _, m in msgs['/imu']])
        n = max(1, int(round(0.25 / np.median(np.diff(t_imu)))))
        shake = np.linalg.norm(acc - np.array([np.convolve(a, np.ones(n) / n, 'same') for a in acc.T]).T, axis=1)
        summary['shake'] = sorted(({'kind': seg['kind'], 'joint': seg.get('joint', ''), 'at_s': seg['start'] - segments[0]['start'],
                                    'max_ms2': float(shake[(t_imu >= seg['start']) & (t_imu <= seg['end'])].max())}
                                   for seg in segments), key=lambda r: -r['max_ms2'])

    summary['step'] = {}
    for seg in (s for s in segments if s['kind'] == 'step'):
        r = step_response(window(joints[seg['joint']], seg), seg)
        summary['step'].setdefault(seg['joint'], []).append(r)

    summary['raw'] = {}
    for seg in (s for s in segments if s['kind'] == 'raw'):
        summary['raw'].setdefault(seg['joint'], []).append(step_response(window(joints[seg['joint']], seg), seg))

    summary['friction'] = {}
    for name in sorted({s['joint'] for s in sweeps}):
        by_speed = {}
        for seg in (s for s in sweeps if s['joint'] == name):
            s = window(joints[name], seg)
            r = friction(s['q'], s['v'], s['i'], seg['speed'])
            if r:
                by_speed[seg['speed']] = r
        entry = {'by_speed': {str(w): r for w, r in by_speed.items()}}
        if len(by_speed) >= 2:
            entry.update(fit({w: r['F_Nm'] for w, r in by_speed.items()}))
        summary['friction'][name] = entry

    if '/camera/color/camera_info' in msgs:
        cam = msgs['/camera/color/camera_info']
        k = cam[0][1].k
        t = np.array([stamp(m) for _, m in cam])
        recv = np.array([r for r, _ in cam])
        summary['camera'] = {'fx': k[0], 'fy': k[4], 'cx': k[2], 'cy': k[5], 'rate_hz': float(1 / np.median(np.diff(t))),
                             'stamp_to_receive_median_s': float(np.median(recv - t)),
                             'vs_joint_states_s': float(np.median(recv - t) - np.median(js['recv'] - js['t']))}

    summary['wheel'] = []
    for seg in (s for s in segments if s['kind'] == 'wheel'):
        cmd = [r for r, _ in msgs.get('/cmd_vel', []) if seg['start'] <= r <= seg['end']]
        left = window(joints['wheel_left_joint'], seg)
        right = window(joints['wheel_right_joint'], seg)
        expected = np.array([seg['linear'] - seg['angular'] * WHEEL_SEPARATION / 2,
                             seg['linear'] + seg['angular'] * WHEEL_SEPARATION / 2]) / WHEEL_RADIUS
        r = {'linear': seg['linear'], 'angular': seg['angular']}
        for side, s, e in (('left', left, expected[0]), ('right', right, expected[1])):
            on = (s['t'] > seg['start'] + 2.0) & (s['t'] < seg['start'] + 3.0)  # last second of the 3 s command
            half = np.nonzero(np.abs(s['v']) > 0.5 * abs(e))[0]
            r[side] = {'ratio': float(s['v'][on].mean() / e),
                       'delay_to_half_s': float(s['t'][half[0]] - cmd[0]) if len(half) and cmd else None}
        summary['wheel'].append(r)

    log = [m.msg for _, m in msgs.get('/rosout', [])]
    summary['link'] = {'missed_cycles': sum('in a row' in m for m in log),
                       'errors': sum(m in ('OpenCR feedback lost', 'cannot write the wheel and joint goals') for m in log)}

    (run / 'summary.json').write_text(json.dumps(summary, indent=1))
    report(summary)


def report(s):
    j = s['joint_states']
    print(f"joint_states  period median {j['period_median_s'] * 1e3:.1f} ms, p99 {j['period_p99_s'] * 1e3:.1f} ms")
    print(f"bus period    {s['bus_period_s'] * 1e3:.1f} ms (= joint_states period: not slower than the controller)" if s['bus_period_s']
          else 'bus period    no sweep data')
    if s['stow']:
        print('stow          ' + ', '.join(f"{n} {v['error_deg']:+.2f} deg ({v['error_ticks']:+.0f} tick) {v['current_A']:+.3f} A"
                                       for n, v in s['stow'].items()))
    if s.get('imu_still', {}).get('samples'):
        m = s['imu_still']
        print(f"imu still     gyro bias {np.round(m['gyro_bias_rad_s'], 4)} sd {np.round(m['gyro_sd_rad_s'], 4)} rad/s, "
              f"|acc| {m['acc_norm_mean']:.3f}")
    for kind in ('step', 'raw'):  # raw: the servo profile off
        for name, rows in s.get(kind, {}).items():
            print(f'{kind:4s} {name}   ' + '; '.join(
                f"delay {r['delay_s'] * 1e3:.0f} ms, peak {r['peak_s'] * 1e3:.0f} ms, overshoot {r['overshoot'] * 100:.1f} %, "
                f"settle {r['settle_s']:.2f} s, end {r['final_error_deg']:+.2f} deg" if r['delay_s'] is not None else 'no move'
                for r in rows))
    for name, f in s['friction'].items():
        speeds = ', '.join(f"F({w}) {r['F_Nm']:.4f}+-{r['F_sd']:.4f} Nm" for w, r in f['by_speed'].items())
        fitted = f" -> tau_c {f['tau_c_Nm']:.4f} Nm, b {f['b_Nms_per_rad']:.4f} Nm.s/rad" if 'tau_c_Nm' in f else ''
        print(f'friction {name} {speeds}{fitted}')
    if 'camera' in s:
        c = s['camera']
        print(f"camera        fx {c['fx']:.2f} fy {c['fy']:.2f} cx {c['cx']:.2f} cy {c['cy']:.2f}, {c['rate_hz']:.1f} Hz, "
              f"stamp->receive {c['stamp_to_receive_median_s'] * 1e3:.0f} ms ({c['vs_joint_states_s'] * 1e3:+.0f} ms vs joint_states)")
    for w in s['wheel']:
        print(f"wheel {w['linear']} m/s {w['angular']} rad/s  " + ', '.join(
            f"{side} ratio {w[side]['ratio']:.3f} delay {w[side]['delay_to_half_s'] * 1e3:.0f} ms" if w[side]['delay_to_half_s']
            is not None else f'{side} no move' for side in ('left', 'right')))
    if s.get('shake'):
        print('shake (base)  ' + ', '.join(f"{r['kind']} {r['joint']} {r['max_ms2']:.2f}" for r in s['shake'][:5]) + ' m/s2')
    print(f"link          {s['link']['missed_cycles']} missed cycles, {s['link']['errors']} errors")


def check():
    """Synthetic sweep: tau_c 0.05 Nm, b 0.1 Nm.s/rad plus a gravity term; the fit must give them back."""
    rng = np.random.default_rng(0)
    by_speed = {}
    for w in (0.2, 0.5):
        q = np.tile(np.linspace(-0.5, 0.5, 400), 2)
        v = np.repeat([w, -w], 400)
        i = (0.3 * np.cos(q) + np.sign(v) * (0.05 + 0.1 * w)) / KT + rng.normal(0, 0.003, q.size)
        by_speed[w] = friction(q, v, i, w)['F_Nm']
    r = fit(by_speed)
    assert abs(r['b_Nms_per_rad'] - 0.1) < 0.01 and abs(r['tau_c_Nm'] - 0.05) < 0.005, r
    seg = {'start': 0.0, 'target': 0.3}
    t = np.arange(0, 2, 0.02)
    q = np.where(t < 0.1, 0.0, 0.29 * (1 - np.exp(-(t - 0.1) / 0.1)))  # rests 0.01 rad short of the target
    r = step_response({'t': t, 'q': q}, seg)
    assert abs(r['delay_s'] - 0.12) < 0.03 and r['overshoot'] < 1e-3 and 0.4 < r['settle_s'] < 0.6, r
    assert abs(r['final_error_deg'] + np.degrees(0.01)) < 0.05, r
    print('check ok')


if __name__ == '__main__':
    if sys.argv[1:] == ['--check']:
        check()
    else:
        analyze(sys.argv[1])
