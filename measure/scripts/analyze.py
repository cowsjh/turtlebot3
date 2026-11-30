"""Results of one run.py run (arm, wheel, stiction or drive): reads <run>/bag and <run>/segments.json, prints every item and writes <run>/summary.json.
    python3 measure/scripts/analyze.py measure/bags/<yyyy-mm-dd_HHMMSS>_run
    python3 measure/scripts/analyze.py --check      # self-test of the friction fits on synthetic data
Currents are A (the servo's Present Current); torques use KT below.
"""
import json
import math
import sys
import warnings
from pathlib import Path

import numpy as np

warnings.filterwarnings('ignore', 'Use read_next_ext', DeprecationWarning)
KT = 1.78  # Nm/A, XM430-W350 stall 4.1 Nm / 2.3 A at 12 V (approximate at low current)
TICK = 2 * np.pi / 4096  # rad
GRIPPER_M_PER_RAD, GRIPPER_ZERO_M = -0.015, -0.0033  # the plugin's finger travel per servo angle and its zero
WHEEL_RADIUS, WHEEL_SEPARATION = 0.0325, 0.287  # controllers.yaml radius (cmd_vel -> wheel speed, odom), firmware separation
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


def step_response(s, seg, ref=None):
    """Delay from the command to the first 2-tick move; overshoot (fraction of the travel) and 2 % settling time
    measured against the final resting value, since gravity leaves a steady error to the target.
    robot_delay_s: from the controller reference passing 2 ticks to the joint doing the same, both robot stamps, so
    it holds when the launch runs on another machine (delay_s mixes this machine's clock with the robot's).
    peak_s is None without overshoot (argmax of a plateau), settle_s None if outside the band later than 0.25 s before the window ends."""
    q0, target = s['q'][0], seg['target']
    final = s['q'][-5:].mean()
    travel = final - q0
    t0 = seg['start']
    moved = np.nonzero(np.abs(s['q'] - q0) > 2 * TICK)[0]
    band = max(2 * TICK, 0.02 * abs(travel))
    outside = np.nonzero(np.abs(s['q'] - final) > band)[0]
    over = max(0.0, np.max((s['q'] - final) * np.sign(travel))) if travel else 0.0
    robot_delay = None
    if ref is not None and len(moved):
        led = np.nonzero(np.abs(ref['q'] - ref['q'][0]) > 2 * TICK)[0]
        if len(led):
            robot_delay = float(s['t'][moved[0]] - ref['t'][led[0]])
    return {
        'delay_s': float(s['t'][moved[0]] - t0) if len(moved) else None,
        'robot_delay_s': robot_delay,
        'overshoot': float(over / abs(travel)) if travel else 0.0,
        'peak_s': float(s['t'][np.argmax((s['q'] - q0) * np.sign(travel))] - t0) if over > 2 * TICK else None,
        'settle_s': (float(s['t'][outside[-1] + 1] - t0) if s['t'][-1] - s['t'][outside[-1]] > 0.25 else None) if len(outside) else 0.0,
        'final_error_deg': float(np.degrees(final - target)),
    }


def reference_series(msgs):
    """{joint: dict(t, q)} of the arm controller's reference trajectory point, robot stamps."""
    rows = msgs.get('/arm_controller/controller_state', [])
    if not rows:
        return {}
    t = np.array([stamp(m) for _, m in rows])
    return {name: {'t': t, 'q': np.array([m.reference.positions[k] for _, m in rows])}
            for k, name in enumerate(rows[0][1].joint_names)}


def breakaway(s, direction):
    """Current (A) at the first 2-tick move of a creep from rest: the largest 3-sample mean in the creep direction
    up to that move. None if the joint never moved."""
    moved = np.nonzero((s['q'] - s['q'][:3].mean()) * direction > 2 * TICK)[0]
    if not len(moved) or moved[0] < 3:
        return None
    i = np.convolve(s['i'][:moved[0] + 1], np.ones(3) / 3, 'valid')
    return float(i[np.argmax(i * direction)])


def static_friction(rows):
    """F_s = Kt (I_up - I_down) / 2 and the gravity torque Kt (I_up + I_down) / 2 from breakaway currents."""
    up = [r['i'] for r in rows if r['direction'] > 0 and r['i'] is not None]
    down = [r['i'] for r in rows if r['direction'] < 0 and r['i'] is not None]
    if not up or not down:
        return None
    return {'F_s_Nm': KT * (np.mean(up) - np.mean(down)) / 2, 'gravity_Nm': KT * (np.mean(up) + np.mean(down)) / 2,
            'spread_Nm': KT * max(np.ptp(up), np.ptp(down)) / 2, 'n': len(up) + len(down)}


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
    refs = reference_series(msgs)
    summary = {}

    js = joints['joint1']
    dt = np.diff(js['t'])
    summary['joint_states'] = {'period_median_s': float(np.median(dt)), 'period_p99_s': float(np.percentile(dt, 99)),
                               'stamp_to_receive_median_s': float(np.median(js['recv'] - js['t']))}
    sweeps = [s for s in segments if s['kind'] == 'sweep']
    summary['bus_period_s'] = bus_period(joints, sweeps)

    still = next((s for s in segments if s['kind'] == 'still'), None)
    summary['stow'] = {}
    for name, target in zip(['joint1', 'joint2', 'joint3', 'joint4'], (still or {}).get('target') or []):
        s = window(joints[name], still)
        summary['stow'][name] = {'error_deg': float(np.degrees(s['q'].mean() - target)),
                                 'error_ticks': float((s['q'].mean() - target) / TICK),
                                 'current_A': float(s['i'].mean())}
    if '/imu' in msgs and still:
        imu = [(stamp(m), m) for _, m in msgs['/imu']]
        imu = [m for t, m in imu if still['start'] <= t <= still['end']]
        gyro = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in imu])
        acc = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for m in imu])
        summary['imu_still'] = {'samples': len(imu), 'gyro_zero_fraction': float(np.mean(np.all(gyro == 0, axis=1))),
                                'gyro_bias_rad_s': gyro.mean(0).tolist(),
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
        ref = window(refs[seg['joint']], seg) if seg['joint'] in refs else None
        summary['step'].setdefault(seg['joint'], []).append(step_response(window(joints[seg['joint']], seg), seg, ref))

    summary['raw'] = {}
    for seg in (s for s in segments if s['kind'] == 'raw'):
        ref = window(refs[seg['joint']], seg) if seg['joint'] in refs else None
        summary['raw'].setdefault(seg['joint'], []).append(step_response(window(joints[seg['joint']], seg), seg, ref))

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

    creeps = {}
    for seg in (s for s in segments if s['kind'] == 'creep'):
        creeps.setdefault((seg['joint'], seg['pose']), []).append(
            {'direction': seg['direction'], 'i': breakaway(window(joints[seg['joint']], seg), seg['direction'])})
    summary['stiction'] = {f'{j} {pose}': {**(static_friction(rows) or {}), 'missed': sum(r['i'] is None for r in rows)}
                           for (j, pose), rows in creeps.items()}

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
        cmd = [stamp(m) for _, m in msgs.get('/cmd_vel', []) if seg['start'] <= stamp(m) <= seg['end']]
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

    # drive: odom results are in segments.json (run.py measured them while driving)
    summary['drive'] = [{k: v for k, v in seg.items() if k not in ('start', 'end')}
                        for seg in segments if seg['kind'] in ('move', 'tape', 'spin') and 'final' in seg]
    grips = [s for s in segments if s['kind'] == 'grip' and s.get('gap_mm') is not None and s.get('present') is not None]
    if len(grips) >= 2:  # gap vs servo angle (the plugin's -0.015 m/rad undone): mm per rad and the closed angle
        angle = (np.array([g['present'] for g in grips]) - GRIPPER_ZERO_M) / GRIPPER_M_PER_RAD
        gap = np.array([g['gap_mm'] for g in grips])
        k, c = np.polyfit(angle, gap, 1)
        summary['gripper'] = {'points': [(g['present'], g['gap_mm']) for g in grips], 'mm_per_rad': float(k),
                              'gap_at_zero_mm': float(c), 'residual_mm': float(np.std(gap - (k * angle + c))),
                              'urdf_gap_mm': [2 * (g['present'] + 0.0098) * 1e3 for g in grips]}

    t0, t1 = segments[0]['start'], segments[-1]['end']
    log = [m.msg for _, m in msgs.get('/rosout', []) if t0 <= m.stamp.sec + m.stamp.nanosec * 1e-9 <= t1]
    summary['link'] = {'overruns': sum(m.startswith('Overrun detected') for m in log),
                       'missed_reads': sum('in a row' in m for m in log),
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
        print(f"imu still     gyro bias {np.round(m['gyro_bias_rad_s'], 4)} sd {np.round(m['gyro_sd_rad_s'], 4)} rad/s "
              f"({m.get('gyro_zero_fraction', 0) * 100:.0f} % all zero: firmware deadband, not noise), |acc| {m['acc_norm_mean']:.3f}")
    for kind in ('step', 'raw'):  # raw: the servo profile off
        for name, rows in s.get(kind, {}).items():
            print(f'{kind:4s} {name}   ' + '; '.join(
                f"delay {r['delay_s'] * 1e3:.0f} ms" + (f" (robot {r['robot_delay_s'] * 1e3:.0f})" if r.get('robot_delay_s') is not None else '')
                + (f", peak {r['peak_s'] * 1e3:.0f} ms" if r['peak_s'] is not None else '') + f", overshoot {r['overshoot'] * 100:.1f} %, "
                + (f"settle {r['settle_s']:.2f} s" if r['settle_s'] is not None else 'not settled') + f", end {r['final_error_deg']:+.2f} deg"
                if r['delay_s'] is not None else 'no move' for r in rows))
    for name, f in s['friction'].items():
        speeds = ', '.join(f"F({w}) {r['F_Nm']:.4f}+-{r['F_sd']:.4f} Nm" for w, r in f['by_speed'].items())
        fitted = f" -> tau_c {f['tau_c_Nm']:.4f} Nm, b {f['b_Nms_per_rad']:.4f} Nm.s/rad" if 'tau_c_Nm' in f else ''
        print(f'friction {name} {speeds}{fitted}')
    for name, r in s.get('stiction', {}).items():
        print(f"stiction {name:12s} F_s {r['F_s_Nm']:.3f} Nm (spread {r['spread_Nm']:.3f}), gravity {r['gravity_Nm']:+.3f} Nm, "
              f"{r['n']} creeps" + (f", {r['missed']} no move" if r['missed'] else '') if 'F_s_Nm' in r
              else f"stiction {name:12s} no breakaway in one direction")
    if 'camera' in s:
        c = s['camera']
        print(f"camera        fx {c['fx']:.2f} fy {c['fy']:.2f} cx {c['cx']:.2f} cy {c['cy']:.2f}, {c['rate_hz']:.1f} Hz, "
              f"stamp->receive {c['stamp_to_receive_median_s'] * 1e3:.0f} ms ({c['vs_joint_states_s'] * 1e3:+.0f} ms vs joint_states)")
    for w in s['wheel']:
        print(f"wheel {w['linear']} m/s {w['angular']} rad/s  " + ', '.join(
            f"{side} ratio {w[side]['ratio']:.3f} delay {w[side]['delay_to_half_s'] * 1e3:.0f} ms" if w[side]['delay_to_half_s']
            is not None else f'{side} no move' for side in ('left', 'right')))
    for d in s.get('drive', []):
        unit = 'rad' if d.get('motion') == 'ang' or d['kind'] == 'spin' else 'm'
        err = d['final'] - d['target']
        line = (f"{d['kind']:4s} {unit:3s} target {d['target']:+.3f} at {d['speed']:.2f}/s: stop command at {d['at_stop']:+.4f}, "
                f"after 1.5 s {d['final']:+.4f} ({err:+.4f}, {err / abs(d['target']) * 100:+.1f} %)")
        if d.get('tape_mm'):
            line += (f"; tape {d['tape_mm']:.1f} mm vs odom {d['final'] * 1e3:.1f}: wheel radius x "
                     f"{d['tape_mm'] / (d['final'] * 1e3):.4f} = {WHEEL_RADIUS * d['tape_mm'] / (d['final'] * 1e3) * 1e3:.2f} mm")
        if d.get('off_deg') is not None:
            true = d['target'] + math.radians(d['off_deg'])  # the robot really turned two turns plus the offset
            line += (f"; turned {math.degrees(true):.1f} deg vs odom {math.degrees(d['final']):.1f}: separation x "
                     f"{d['final'] / true:.4f} = {WHEEL_SEPARATION * d['final'] / true * 1e3:.1f} mm (radius as set)")
        print(line)
    if s.get('gripper'):
        g = s['gripper']
        for (pos, gap), model in zip(g['points'], g['urdf_gap_mm']):
            print(f'gripper       joint {pos:+.4f} m: caliper {gap:.1f} mm, URDF pads {model:.1f} mm')
        print(f"gripper       {g['mm_per_rad']:.2f} mm gap per servo rad (URDF {2 * GRIPPER_M_PER_RAD * 1e3:.1f}), "
              f"{g['gap_at_zero_mm']:.1f} mm at servo angle 0 (URDF {2 * (GRIPPER_ZERO_M + 0.0098) * 1e3:.1f}), residual {g['residual_mm']:.2f} mm")
    if s.get('shake'):
        print('shake (base)  ' + ', '.join(f"{r['kind']} {r['joint']} {r['max_ms2']:.2f}" for r in s['shake'][:5]) + ' m/s2')
    l = s['link']
    print(f"link          {l['overruns']} controller overruns, {l['missed_reads']} missed reads, {l['errors']} errors")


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
    assert r['peak_s'] is None, r  # no overshoot: no peak
    ref = {'t': t, 'q': np.where(t < 0.05, 0.0, 0.3)}
    assert abs(step_response({'t': t, 'q': q}, seg, ref)['robot_delay_s'] - 0.07) < 0.03
    slow = {'t': t, 'q': 0.3 * (1 - np.exp(-t / 1.0))}  # still rising at the end of the window
    assert step_response(slow, seg)['settle_s'] is None
    # creep: P-servo current ramps 0.5 A/s, joint breaks away when Kt I passes gravity 0.2 + direction * F_s 0.3
    rows = []
    for direction in (1, -1):
        t = np.arange(0, 3, 0.01)
        i = direction * 0.5 * t + rng.normal(0, 0.002, t.size)
        k = np.argmax(KT * i * direction > 0.3 + 0.2 * direction)
        q = np.where(t < t[k], 0.0, direction * 0.01 * (t - t[k]) + direction * 3 * TICK)
        i[k:] = (0.2 + direction * 0.25) / KT  # kinetic friction after breakaway
        rows.append({'direction': direction, 'i': breakaway({'q': q, 'i': i}, direction)})
    r = static_friction(rows)
    assert abs(r['F_s_Nm'] - 0.3) < 0.02 and abs(r['gravity_Nm'] - 0.2) < 0.02, r
    print('check ok')


if __name__ == '__main__':
    if sys.argv[1:] == ['--check']:
        check()
    else:
        analyze(sys.argv[1])
