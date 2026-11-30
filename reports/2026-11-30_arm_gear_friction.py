"""Numbers and figures of reports/2026-11-30 arm gear friction.md: the real arm's gear friction split by direction, and
real vs sim (no friction / symmetric friction / directional friction) from the measure bags (re-runs analyze.py).
    source /opt/ros/lyrical/setup.bash
    python3 reports/2026-11-30_arm_gear_friction.py
"""
import contextlib
import io
import json
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

R = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(R / 'measure/scripts'))
import analyze  # noqa: E402

KT = analyze.KT
READ = 0.74  # CURRENT_READ of the sim runs before the directional model (reported current = 0.74 x drive torque)
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
ARM = {  # label: (arm run, stiction run, current scale of that sim)
    'real': ('2026-11-29_154634_arm', '2026-11-29_172623_stiction', 1.0),
    'sim no friction': ('2026-11-29_215402_arm', None, READ),
    'sim symmetric': ('2026-11-30_171435_arm', '2026-11-30_171932_stiction', READ),
    'sim directional': ('2026-11-30_184010_arm', '2026-11-30_184506_stiction', 1.0),
    'sim dir. + link5 COM': ('2026-11-30_191010_arm', '2026-11-30_191504_stiction', 1.0),
    'sim refit': ('2026-11-30_195159_arm', '2026-11-30_195654_stiction', 1.0),
}


def summary(run):
    with contextlib.redirect_stdout(io.StringIO()):
        analyze.analyze(R / 'measure/bags' / run)
    return json.loads((R / 'measure/bags' / run / 'summary.json').read_text())


def sweep_bins(run, scale):
    """{(joint, speed, bin): (torque moving +, torque moving -)} at steady sweep speed, 0.05 rad bins."""
    m = analyze.read_bag(R / 'measure/bags' / run / 'bag')
    J = analyze.joint_series(m)
    out = {}
    for s in json.loads((R / 'measure/bags' / run / 'segments.json').read_text()):
        if s['kind'] != 'sweep':
            continue
        w, sp = analyze.window(J[s['joint']], s), s['speed']
        steady = np.abs(np.abs(w['v']) - sp) < 0.3 * sp
        for e in np.arange(-3, 3, 0.05):
            k = steady & (w['q'] >= e) & (w['q'] < e + 0.05)
            up, down = w['i'][k & (w['v'] > 0)], w['i'][k & (w['v'] < 0)]
            if len(up) and len(down):
                out[(s['joint'], sp, round(e, 2))] = (KT * up.mean() / scale, KT * down.mean() / scale)
    return out


S = {label: (summary(a), summary(st) if st else None, sc) for label, (a, st, sc) in ARM.items()}

# 1. Real friction by direction. Gravity torque from the sims (URDF), the current from the real robot.
#    Back-drive = moving the way gravity pulls (the servo's holding torque has the sign of the gravity compensation).
print('== real gear friction by direction (Nm, and / |gravity|) ==')
real_st, sim_st = S['real'][1]['stiction'], S['sim symmetric'][1]['stiction']
static = {}
for key, r in real_st.items():
    if 'F_s_Nm' not in r:
        continue
    g = sim_st[key]['gravity_Nm'] / READ
    plus, minus = r['gravity_Nm'] + r['F_s_Nm'], r['gravity_Nm'] - r['F_s_Nm']  # breakaway torque moving + / -
    b_plus, b_minus = plus - g, g - minus
    back, lift = (b_plus, b_minus) if g < 0 else (b_minus, b_plus)
    static[key] = (g, back, lift)
    print(f'static  {key:13s} gravity {g:+.3f}  back-drive {back:+.3f} ({back / abs(g) if abs(g) > 0.05 else float("nan"):.2f})'
          f'  lift {lift:+.3f} ({lift / abs(g) if abs(g) > 0.05 else float("nan"):.2f})')
real_b, sim_b = sweep_bins(ARM['real'][0], 1.0), sweep_bins(ARM['sim no friction'][0], READ)
sliding = {}
for j in JOINTS:
    for sp in (0.2, 0.5):
        rows = [(np.mean(sim_b[k]), *real_b[k]) for k in real_b if k[0] == j and k[1] == sp and k in sim_b]
        g, up, down = (np.array(c) for c in zip(*rows))
        back = np.where(g < 0, up - g, g - down)
        lift = np.where(g < 0, g - down, up - g)
        big = np.abs(g) > 0.1
        sliding[(j, sp)] = (len(g), back[big] / np.abs(g[big]) if big.any() else None,
                            lift[big] / np.abs(g[big]) if big.any() else None, back.mean(), lift.mean())
        ratio = (f'back {np.mean(back[big] / np.abs(g[big])):.2f}±{np.std(back[big] / np.abs(g[big])):.2f} '
                 f'lift {np.mean(lift[big] / np.abs(g[big])):+.2f}±{np.std(lift[big] / np.abs(g[big])):.2f} x |g| '
                 f'(n {big.sum()} bins |g|>0.1)' if big.any() else 'no load')
        print(f'sliding {j} {sp} rad/s: mean back {back.mean():+.3f} lift {lift.mean():+.3f} Nm; {ratio}')
# apparent gravity from the two directions (what CURRENT_READ was fitted to)
for j in ('joint2', 'joint3', 'joint4'):
    rows = [(np.mean(sim_b[k]), np.mean(real_b[k])) for k in real_b if k[0] == j and k in sim_b and abs(np.mean(sim_b[k])) > 0.1]
    if rows:
        g, half = (np.array(c) for c in zip(*rows))
        print(f'apparent gravity (half-sum / URDF) {j}: {np.mean(half / g):.2f}')

# 2. Real vs sim
print('\n== real vs sim ==')
for label, (a, st, sc) in S.items():
    stow = a['stow']['joint3']
    print(f"{label:16s} stow joint3 {stow['error_deg']:+.2f} deg {abs(stow['current_A']) * 1e3:.0f} mA | "
          f"raw final j2 {[round(r['final_error_deg'], 2) for r in a['raw']['joint2']]} j3 {[round(r['final_error_deg'], 2) for r in a['raw']['joint3']]} "
          f"| step final j2 {[round(r['final_error_deg'], 2) for r in a['step']['joint2']]} j3 {[round(r['final_error_deg'], 2) for r in a['step']['joint3']]} "
          f"| sweep F j2 {a['friction']['joint2']['by_speed']['0.2']['F_Nm'] / sc:.3f} j3 {a['friction']['joint3']['by_speed']['0.2']['F_Nm'] / sc:.3f} Nm "
          f"| raw overshoot j1/j2 {np.mean([r['overshoot'] for r in a['raw']['joint1']]) * 100:.1f}/{np.mean([r['overshoot'] for r in a['raw']['joint2']]) * 100:.1f} %")
    if st:
        print('   stiction F_s / half-sum gravity (as reported):',
              {k: (round(v['F_s_Nm'], 3), round(v['gravity_Nm'], 3)) for k, v in st['stiction'].items() if 'F_s_Nm' in v})


def finals(a):
    return {j: [r['final_error_deg'] for r in a['raw'][j] + a['step'][j]] for j in ('joint2', 'joint3', 'joint4')}


for label, (a, _, _) in S.items():
    f = finals(a)
    print(f'{label:16s} raw+step final error mean (min-max) deg:',
          {j: f'{np.mean(v):.2f} ({min(v):.2f}-{max(v):.2f})' for j, v in f.items()})

# figures
out = R / 'reports'
fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
keys = [k for k in static if abs(static[k][0]) > 0.05]
x = np.arange(len(keys))
ax[0].bar(x - 0.2, [static[k][1] / abs(static[k][0]) for k in keys], 0.4, label='gravity back-drives', color='#c98a3a')
ax[0].bar(x + 0.2, [static[k][2] / abs(static[k][0]) for k in keys], 0.4, label='servo lifts', color='#4a7ab5')
ax[0].set_xticks(x, keys, rotation=30, fontsize=8)
ax[0].set_ylabel('static friction / |gravity torque|')
ax[0].set_title('real, at rest (creep breakaway)')
ax[0].axhline(0, color='k', lw=0.8)
ax[0].legend(fontsize=8)
keys = [k for k in sliding if sliding[k][1] is not None]
x = np.arange(len(keys))
ax[1].bar(x - 0.2, [np.mean(sliding[k][1]) for k in keys], 0.4, yerr=[np.std(sliding[k][1]) for k in keys],
          color='#c98a3a', capsize=3)
ax[1].bar(x + 0.2, [np.mean(sliding[k][2]) for k in keys], 0.4, yerr=[np.std(sliding[k][2]) for k in keys],
          color='#4a7ab5', capsize=3)
ax[1].set_xticks(x, [f'{j} {sp}' for j, sp in keys], rotation=30, fontsize=8)
ax[1].set_ylabel('sliding friction / |gravity torque|')
ax[1].set_title('real, moving (sweep, rad/s)')
ax[1].axhline(0, color='k', lw=0.8)
fig.tight_layout()
fig.savefig(out / '2026-11-30 real gear friction by direction.png', dpi=120)

fig, ax = plt.subplots(1, 3, figsize=(12, 3.6))
labels = list(S)
colors = ['#444', '#999', '#c98a3a', '#4a7ab5', '#3a9a5a', '#a04ab5']
for a_, j in zip(ax, ('joint2', 'joint3', 'joint4')):
    for n, label in enumerate(labels):
        v = finals(S[label][0])[j]
        a_.scatter([n] * len(v), v, color=colors[n], s=25)
        a_.plot([n - 0.25, n + 0.25], [np.mean(v)] * 2, color=colors[n], lw=2)
    a_.set_xticks(range(len(labels)), labels, rotation=25, fontsize=8)
    a_.set_title(f'{j}: error at rest after raw/step moves')
    a_.set_ylabel('target - position (deg)')
fig.tight_layout()
fig.savefig(out / '2026-11-30 arm sag real vs sim friction.png', dpi=120)

fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
keys = ['joint2 sweep', 'joint2 stow', 'joint3 sweep', 'joint3 stow', 'joint4 sweep', 'joint4 stow']
x = np.arange(len(keys))
for n, (label, w) in enumerate((('real', -0.3), ('sim directional', -0.1), ('sim dir. + link5 COM', 0.1), ('sim refit', 0.3))):
    st = S[label][1]['stiction']
    ax[0].bar(x + w, [st[k]['F_s_Nm'] for k in keys], 0.2, label=label, color=colors[[0, 3, 4, 5][n]])
    ax[1].bar(x + w, [abs(st[k]['gravity_Nm']) for k in keys], 0.2, label=label, color=colors[[0, 3, 4, 5][n]])
for a_, t in zip(ax, ('static friction F_s (half-difference, Nm)', 'gravity from the two directions (half-sum, Nm)')):
    a_.set_xticks(x, keys, rotation=30, fontsize=8)
    a_.set_title(t, fontsize=10)
    a_.legend(fontsize=8)
fig.tight_layout()
fig.savefig(out / '2026-11-30 stiction real vs sim friction.png', dpi=120)
print('figures written')
