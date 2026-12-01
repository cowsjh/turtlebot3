"""Numbers and figures of reports/2026-12-01 digital twin.md, from the measure bags and the parallel.py CSVs.
    source /opt/ros/lyrical/setup.bash && python3 "reports/2026-12-01_digital_twin.py"
"""
import csv
import json
import math
import sys
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

R = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(R / 'measure/scripts'))
import analyze  # noqa: E402
import spin  # noqa: E402
import weight  # noqa: E402

BAGS, LOGS, OUT = R / 'measure/bags', R / 'twin/logs', R / 'reports'
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']


def load_csv(name):
    rows = [r for r in csv.reader(open(LOGS / name)) if len(r) > 2 and r[1] == 'sync']
    t = np.array([float(r[0]) for r in rows])
    v = np.array([[float(x) for x in r[2:]] for r in rows])
    return t, v[:, :9], v[:, 9:]


def bag_joints(run):
    m = analyze.read_bag(BAGS / run / 'bag')['/joint_states']
    t = np.array([s.header.stamp.sec + s.header.stamp.nanosec * 1e-9 for _, s in m])
    q = np.array([[dict(zip(s.name, s.position))[j] for j in JOINTS] for _, s in m])
    w = np.array([[dict(zip(s.name, s.velocity))[j] for j in ('wheel_left_joint', 'wheel_right_joint')] for _, s in m])
    o = np.argsort(t)
    return t[o], q[o], w[o]


def align(csv_name, run, t, real):
    """Offset from CSV time to the bag's stamps: least squares of the CSV's real columns on the bag."""
    bt, bq, bw = bag_joints(run)
    ref = np.c_[bq, bw]
    off0 = datetime.strptime(csv_name[:17], '%Y-%m-%d_%H%M%S').timestamp()

    def cost(off):
        k = (t + off > bt[0]) & (t + off < bt[-1])
        if k.sum() < 100:
            return np.inf
        return sum(np.mean((np.interp(t[k] + off, bt, ref[:, c]) - real[k, c if c < 4 else c + 1]) ** 2)
                   for c in range(6))
    grid = off0 + np.arange(-5, 5, 0.02)
    return grid[int(np.argmin([cost(o) for o in grid]))]


def lag(a, b, kmax=25):
    """Samples (20 ms) by which b trails a (negative: b ahead), and the rms then."""
    n = len(a)
    best = min(range(-kmax, kmax + 1), key=lambda k: np.sqrt(np.mean(
        (a[:n - k] - b[k:]) ** 2 if k >= 0 else (a[-k:] - b[:n + k]) ** 2)))
    k = best
    return k, np.sqrt(np.mean((a[:n - k] - b[k:]) ** 2 if k >= 0 else (a[-k:] - b[:n + k]) ** 2))


print('== 1. wheels on the box: sim / real steady wheel speed per step (CSV, plateau within 95 % of the peak)')
wheel = {}
for label, csv_name, run in (('before', '2026-12-01_111707_parallel.csv', '2026-12-01_111703_wheel_full'),
                             ('after', '2026-12-01_121510_parallel.csv', '2026-12-01_121515_wheel_full')):
    t, real, sim = load_csv(csv_name)
    off = align(csv_name, run, t, real)
    for s in json.loads((BAGS / run / 'segments.json').read_text()):
        if s['kind'] != 'wcmd' or not s['name'].startswith('step'):
            continue
        m = (t + off >= s['start']) & (t + off < s['end'])
        x = real[m, 5]
        p = np.abs(x) > 0.95 * np.abs(x).max()
        wheel.setdefault(s['name'], {})[label] = float(np.median(sim[m, 5][p] / x[p]))
for name, d in wheel.items():
    print(f"  {name:15s} before {d['before']:.3f}  after {d['after']:.3f}")
names = list(wheel)
fig, ax = plt.subplots(figsize=(10, 4))
x = np.arange(len(names))
ax.bar(x - 0.2, [wheel[n]['before'] for n in names], 0.4, label='before (plain integral)', color='#c44e52')
ax.bar(x + 0.2, [wheel[n]['after'] for n in names], 0.4, label='after (conditional integral, I 0.1)', color='#55a868')
ax.axhline(1, color='k', lw=0.8)
ax.set_xticks(x, names, rotation=30, ha='right')
ax.set_ylim(0.97, 1.08)
ax.set_ylabel('sim / real wheel speed, steady part')
ax.set_title('Lifted wheels, same cmd_vel to both robots (wheel_full, parallel mode)')
ax.legend()
fig.tight_layout()
fig.savefig(OUT / '2026-12-01 wheel windup before after.png', dpi=110)

print('\n== 2. arm command path: relayed reference vs fan-out (+ stamp comparison)')
arm = {}
for label, csv_name, run in (('relay', '2026-12-01_121510_parallel.csv', '2026-12-01_121715_arm'),
                             ('fan-out', '2026-12-01_162001_parallel.csv', '2026-12-01_162542_arm')):
    t, real, sim = load_csv(csv_name)
    off = align(csv_name, run, t, real)
    for s in json.loads((BAGS / run / 'segments.json').read_text()):
        if s['kind'] not in ('step', 'raw', 'sweep'):
            continue
        i = JOINTS.index(s['joint'])
        m = (t + off >= s['start']) & (t + off < s['end'])
        if m.sum() < 20:
            continue
        kind = s['kind'] if s['kind'] != 'sweep' else f"sweep {s['speed']}"
        k, rk = lag(real[m, i], sim[m, i])
        e = np.degrees(sim[m, i] - real[m, i])
        arm.setdefault(kind, {}).setdefault(label, []).append((np.sqrt(np.mean(e ** 2)), k * 20, math.degrees(rk)))
for kind, d in arm.items():
    print('  ' + kind + ': ' + ' | '.join(
        f"{lab} rms {np.mean([r[0] for r in v]):.2f} deg, lag {np.median([r[1] for r in v]):+.0f} ms, "
        f"rms at lag {np.mean([r[2] for r in v]):.2f}" for lab, v in d.items()))
kinds = list(arm)
fig, ax = plt.subplots(figsize=(8, 4))
x = np.arange(len(kinds))
for j, (lab, c) in enumerate((('relay', '#c44e52'), ('fan-out', '#55a868'))):
    ax.bar(x + (j - 0.5) * 0.4, [np.mean([r[0] for r in arm[k][lab]]) for k in kinds], 0.4, color=c,
           label=f'{lab}: lag {np.median([r[1] for k in kinds for r in arm[k][lab]]):+.0f} ms (median)')
ax.set_xticks(x, kinds)
ax.set_ylabel('sim - real rms (deg), per segment, mean')
ax.set_title('Arm, run.py arm on the box: relayed reference vs fan-out')
ax.legend()
fig.tight_layout()
fig.savefig(OUT / '2026-12-01 arm relay vs fanout.png', dpi=110)

print('\n== 3. leader-arm teleop (fan-out)')
for label, csv_name in (('teleop', '2026-12-01_171111_parallel.csv'), ('teleop + bag on the PC', '2026-12-01_171816_parallel.csv')):
    t, real, sim = load_csv(csv_name)
    k, rk = lag(real[:, :4], sim[:, :4])
    e = np.degrees(sim[:, :4] - real[:, :4])
    print(f"  {label:24s} {len(t) * 0.02:4.0f} s, arm range {np.degrees(np.ptp(real[:, :4], 0)).round().tolist()} deg, "
          f"rms {np.sqrt(np.mean(e ** 2)):.2f} deg, sim {'behind' if k >= 0 else 'ahead'} {abs(k) * 20} ms -> rms {math.degrees(rk):.2f}")

print('\n== 4. weight test (91 g at the wrist)')
weight.main(BAGS / '2026-12-01_165910_weight', 'link5')

print('\n== 5. turns in place: odom / real (box face in /scan; gyro where the face did not fit)')
cases = [('real, desk', '2026-12-01_175048_spin', 0.288), ('sim, 18 mm cylinder', '2026-12-01_174536_spin', 0.288),
         ('sim, casters frictionless', '2026-12-01_175605_spin', 0.288), ('sim, 4 mm cylinder', '2026-12-01_180046_spin', 0.288),
         ('sim, sphere', '2026-12-01_182427_spin', 0.287), ('sim, 2 mm cylinder', '2026-12-01_183941_spin', 0.287)]
spins = []
for label, run, sep in cases:
    m = analyze.read_bag(BAGS / run / 'bag')
    ot = np.array([t for t, _ in m['/odom']])
    oy = np.unwrap([spin.yaw(x.pose.pose.orientation) for _, x in m['/odom']])
    it = np.array([t for t, _ in m['/imu']])
    gz = np.array([x.angular_velocity.z for _, x in m['/imu']])
    scans = m.get('/scan', [])
    box, gyro = [], []
    for s in json.loads((BAGS / run / 'segments.json').read_text()):
        a1, b0 = s['start'] + spin.STILL_S, s['end'] - spin.STILL_S
        odom = np.interp(b0, ot, oy) - np.interp(a1, ot, oy)
        k = (it > a1) & (it < b0)
        g = float(np.sum(np.diff(it[k]) * (gz[k][1:] + gz[k][:-1]) / 2))
        gyro.append(odom / g)
        fa, _, ra = spin.face_direction([x for t, x in scans if s['start'] < t < a1])
        fb, _, rb = spin.face_direction([x for t, x in scans if b0 < t < s['end']], fa - math.remainder(g, 2 * math.pi) if fa is not None else None)
        if fa is not None and fb is not None and max(ra, rb) <= spin.LINE_RMS:
            real_turn = round(odom / (2 * math.pi)) * 2 * math.pi - math.atan2(math.sin(fb - fa), math.cos(fb - fa))
            if abs(real_turn - g) < spin.GYRO_CHECK:
                box.append(odom / real_turn)
    ratio = np.mean(box) if box else np.mean(gyro)
    spins.append((label, ratio, sep * ratio, 'box' if box else 'gyro', len(box) or len(gyro)))
    print(f'  {label:26s} odom/real {ratio:.4f} ({spins[-1][3]}, n {spins[-1][4]}), effective separation {sep * ratio:.4f} m')
fig, ax = plt.subplots(figsize=(9, 4))
ax.bar(range(len(spins)), [s[2] for s in spins], color=['#4c72b0'] + ['#c44e52'] * 3 + ['#dd8452', '#55a868'])
ax.axhline(spins[0][2], color='#4c72b0', ls='--', lw=1, label=f'real {spins[0][2]:.4f} m')
ax.set_xticks(range(len(spins)), [s[0] for s in spins], rotation=20, ha='right')
ax.set_ylim(0.28, 0.31)
ax.set_ylabel('effective wheel separation (m)')
ax.set_title('Turns in place: separation that would make odom right')
ax.legend()
fig.tight_layout()
fig.savefig(OUT / '2026-12-01 turn in place real vs sim.png', dpi=110)
print('\nfigures written to reports/')
