"""Numbers and figures of reports/2026-11-29 sim arm calibration.md: real arm vs the Isaac virtual robot after each
fix. Reads measure/bags/<run>/bag (re-runs analyze.py) and the headless probe logs given as arguments.
    source /opt/ros/lyrical/setup.bash
    python3 reports/2026-11-29_sim_arm_calibration.py reports/2026-11-29_friction_probe.log
"""
import contextlib, io, json, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

R = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(R / 'measure/scripts'))
import analyze  # noqa: E402

KT, K = analyze.KT, 18.9
RUNS = [  # label, run, what changed
    ('real (laptop)', '2026-11-29_154634_arm', 'OpenCR on the PC'),
    ('real (Pi)', '2026-11-29_165340_arm', 'bringup on the Pi'),
    ('S1', '2026-11-29_171844_arm', '120 Hz, friction 0.104/0.119, D 0.90 J 0.0135'),
    ('S2', '2026-11-29_173452_arm', '+ static friction 0.29/0.36, dynamic 0.15/0.17'),
    ('S3', '2026-11-29_181307_arm', 'no friction, D 1.04 J 0.0055'),
    ('S4', '2026-11-29_183304_arm', '+ headless viewport off (real time), no camera'),
    ('S5', '2026-11-29_184529_arm', '+ arm velocity from position change'),
    ('S6', '2026-11-29_203119_arm', '+ sim time (/clock), 200 Hz physics; headless, camera on'),
    ('S7', '2026-11-29_205210_arm', 'S6 in the GUI, camera on'),
]
STICTION = [('real', '2026-11-29_172623_stiction'), ('sim S2', '2026-11-29_173947_stiction')]


def summary(run):
    with contextlib.redirect_stdout(io.StringIO()):
        analyze.analyze(R / 'measure/bags' / run)
    return json.loads((R / 'measure/bags' / run / 'summary.json').read_text())



rows = {}
for label, run, what in RUNS:
    s = summary(run)
    raw = s['raw']
    j3 = s['stow']['joint3']
    rows[label] = {
        'bus_ms': s['bus_period_s'] * 1e3 if s['bus_period_s'] else None,
        'stow_j3_deg': j3['error_deg'],
        'stow_j3_reported_Nm': abs(j3['current_A']) * KT,
        'stow_j3_K_err_Nm': K * abs(np.radians(j3['error_deg'])),
        'raw_peak_j2_s': np.mean([r['peak_s'] for r in raw['joint2'] if r['peak_s'] is not None]),
        'raw_over_pct': {j: np.mean([r['overshoot'] for r in raw[j]]) * 100 for j in raw},
        'raw_settle_j3_s': np.mean([r['settle_s'] for r in raw['joint3']]),
        'raw_settle_j4_s': np.mean([r['settle_s'] for r in raw['joint4']]),
        'raw_robot_delay_ms': np.mean([r['robot_delay_s'] for j in raw for r in raw[j] if r.get('robot_delay_s') is not None]) * 1e3,
        'step_robot_delay_ms': np.mean([r['robot_delay_s'] for j in s['step'] for r in s['step'][j] if r.get('robot_delay_s') is not None]) * 1e3,
        'what': what,
    }
print('run          bus  stowJ3  rep/K*err Nm   peakJ2  over j1/j2/j3/j4 %   settleJ3/J4  delay raw/step ms')
for k, r in rows.items():
    o = r['raw_over_pct']
    print(f"{k:12s} {r['bus_ms']:5.1f} {r['stow_j3_deg']:+6.2f}  {r['stow_j3_reported_Nm']:.3f}/{r['stow_j3_K_err_Nm']:.3f}  "
          f"{r['raw_peak_j2_s']:.3f}  {o['joint1']:4.1f}/{o['joint2']:4.1f}/{o['joint3']:4.1f}/{o['joint4']:4.1f}  "
          f"{r['raw_settle_j3_s']:.2f}/{r['raw_settle_j4_s']:.2f}  {r['raw_robot_delay_ms']:.0f}/{r['step_robot_delay_ms']:.0f}  ({r['what']})")

stiction = {}
for label, run in STICTION:
    s = summary(run)
    stiction[label] = s['stiction']
    print('stiction', label, {k: (round(v['F_s_Nm'], 3), round(v['gravity_Nm'], 3)) for k, v in s['stiction'].items() if 'F_s_Nm' in v})

probe = {}
for line in Path(sys.argv[1]).read_text().splitlines() if len(sys.argv) > 1 else []:
    head, _, body = line.partition(' ')
    if head in ('none', 'dyn_only', 'measured'):
        d = json.loads(body)
        probe[head] = d
        print('probe', head, 'stow j3', d['stow_error_deg'][2], 'hold j3 min/max', min(d['joint3_hold_deg_each_s']), max(d['joint3_hold_deg_each_s']))

out = R / 'reports'
# figure 1: raw step response, real vs sim stages
labels = list(rows)
fig, ax = plt.subplots(1, 3, figsize=(13, 3.6))
for a, key, title, unit in ((ax[0], 'raw_peak_j2_s', 'raw step peak time, joint2', 's'),
                            (ax[1], 'raw_settle_j3_s', 'raw step settling time, joint3', 's'),
                            (ax[2], 'raw_robot_delay_ms', 'raw step delay (robot side), mean of 16', 'ms')):
    v = [rows[k][key] for k in labels]
    a.bar(labels, v, color=['#444', '#777'] + ['#4a7ab5'] * (len(labels) - 2))
    a.axhline(rows['real (laptop)'][key], color='k', ls='--', lw=1, label='real (laptop)')
    a.set_title(title); a.set_ylabel(unit); a.tick_params(axis='x', rotation=45); a.legend(fontsize=8)
fig.tight_layout(); fig.savefig(out / '2026-11-29 sim raw step vs real.png', dpi=120)

# figure 2: joint3 stow sag
names = ['real (laptop)'] + [f'probe {k}' for k in probe] + [k for k in labels if k.startswith('S')]
vals = [rows['real (laptop)']['stow_j3_deg']] + [probe[k]['stow_error_deg'][2] for k in probe] + [rows[k]['stow_j3_deg'] for k in labels if k.startswith('S')]
fig, a = plt.subplots(figsize=(8, 3.6))
a.bar(names, vals, color=['#444'] + ['#c98a3a'] * len(probe) + ['#4a7ab5'] * (len(names) - 1 - len(probe)))
if 'measured' in probe:
    h = probe['measured']['joint3_hold_deg_each_s']
    a.errorbar([names.index('probe measured')], [np.mean(h)], yerr=[[np.mean(h) - min(h)], [max(h) - np.mean(h)]], color='k', capsize=4)
a.axhline(np.degrees(0.468 / K), color='r', ls=':', label='gravity / stiffness (no friction)')
a.set_ylabel('joint3 error at stow (deg)'); a.tick_params(axis='x', rotation=45); a.legend(fontsize=8)
fig.tight_layout(); fig.savefig(out / '2026-11-29 joint3 stow sag.png', dpi=120)

# figure 3: reported torque vs stiffness x error at stow (virtual OpenCR current check)
sims = [k for k in labels if k.startswith('S')]
x = np.arange(len(sims))
fig, a = plt.subplots(figsize=(7, 3.4))
a.bar(x - 0.2, [rows[k]['stow_j3_reported_Nm'] for k in sims], 0.4, label='reported current x Kt')
a.bar(x + 0.2, [rows[k]['stow_j3_K_err_Nm'] for k in sims], 0.4, label='stiffness x error')
a.set_xticks(x, sims); a.set_ylabel('joint3 torque at stow (Nm)'); a.legend(fontsize=8)
fig.tight_layout(); fig.savefig(out / '2026-11-29 virtual current check.png', dpi=120)
print('figures written to', out)
