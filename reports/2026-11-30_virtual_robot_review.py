"""Numbers and figures of reports/2026-11-30 virtual robot review.md. Reads the real and sim wheel bags and the logs of
the sim checks in reports/2026-11-30_logs/ (their output lines, copied from the runs).
    source /opt/ros/lyrical/setup.bash
    python3 reports/2026-11-30_virtual_robot_review.py
"""
import ast
import json
import re
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

R = Path(__file__).resolve().parent.parent
LOGS = R / 'reports/2026-11-30_logs'
sys.path.insert(0, str(R / 'measure/scripts'))
import analyze  # noqa: E402

BOARD_PATH = 0.035  # s, cmd_vel stamp -> the board's write on the real robot (dead time of the wheel fit)


def wheel_trace(run, seconds=0.4):
    """Left wheel speed after the 0.1 m/s command of a run.py wheel bag: (t from the cmd_vel stamp, v)."""
    m = analyze.read_bag(R / 'measure/bags' / run / 'bag')
    js = analyze.joint_series(m)
    seg = next(s for s in json.loads((R / 'measure/bags' / run / 'segments.json').read_text())
               if s['kind'] == 'wheel' and s['linear'] > 0)
    t0 = next(analyze.stamp(x) for _, x in m['/cmd_vel'] if seg['start'] <= analyze.stamp(x) and x.twist.linear.x)
    w = analyze.window(js['wheel_left_joint'], seg)
    k = (w['t'] >= t0) & (w['t'] <= t0 + seconds)
    return w['t'][k] - t0, np.abs(w['v'][k])


def probe(name):
    """The 'step 0.1 m/s' line of a wheels.py log: speeds every 10 ms after the board write, peak, travel."""
    line = next(l for l in (LOGS / name).read_text().splitlines() if l.startswith('step'))
    v = ast.literal_eval(re.search(r'every 10 ms (\[.*?\])', line).group(1))
    peak = float(re.search(r'peak ([\d.]+)', line).group(1))
    travel = int(re.search(r'body travel (\d+) mm', line).group(1))
    return np.arange(len(v)) * 0.01, np.array(v), peak, travel


target = 0.1 / 0.033
t_real, v_real = wheel_trace('2026-11-29_162848_wheel')  # real, lifted, OpenCR on the PC
t_old, v_old = wheel_trace('2026-11-29_220450_wheel')    # sim before: velocity drive damping 2.0, on the floor
t_new, v_new, peak_new, _ = probe('wheels_lift.log')       # sim now, lifted
_, _, peak_target, _ = probe('wheels_lift_drive_target.log')
_, _, peak_floor, travel_floor = probe('wheels_floor.log')
half = lambda t, v: float(t[np.argmax(v > 0.5 * target)])  # noqa: E731
print(f'wheel, lifted, from the cmd_vel stamp: real half {half(t_real, v_real) * 1e3:.0f} ms; sim now half '
      f'{(half(t_new, v_new) + BOARD_PATH) * 1e3:.0f} ms (board write + {BOARD_PATH * 1e3:.0f}); sim before (floor) '
      f'half {half(t_old, v_old) * 1e3:.0f} ms')
print(f'wheel peak / target: real {v_real.max() / target:.3f}, sim now {peak_new:.3f}, sim with a drive position '
      f'target {peak_target:.3f}; floor 3 s travel {travel_floor} mm (300), peak {peak_floor:.3f}')

speed = {}
for line in (LOGS / 'speed.log').read_text().splitlines():
    if line and not line.startswith('#'):
        mode, case, x = line.split()
        speed[f'{mode}\n{case}'] = float(x)
print('speed (x real time):', {k.replace(chr(10), ' '): v for k, v in speed.items()})
for name in ('grasp.log', 'board.log'):
    print(name, '|', ' | '.join((LOGS / name).read_text().splitlines()))

fig, ax = plt.subplots(figsize=(7.5, 3.8))
ax.plot(t_real * 1e3, v_real, 'k-', label='real, lifted (OpenCR on the PC)')
ax.plot((t_new + BOARD_PATH) * 1e3, v_new, 'o-', color='#4a7ab5', label=f'sim now, lifted (board write + {BOARD_PATH * 1e3:.0f} ms)')
ax.plot(t_old * 1e3, v_old, 's--', color='#c98a3a', label='sim before (damping 2.0, floor)')
ax.axhline(target, color='gray', ls=':', lw=1)
ax.axhline(target / 2, color='gray', ls=':', lw=1)
ax.set_xlabel('time from the cmd_vel stamp (ms)')
ax.set_ylabel('left wheel speed (rad/s)')
ax.set_title('0.1 m/s step')
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(R / 'reports/2026-11-30 wheel step real vs sim.png', dpi=120)

fig, ax = plt.subplots(figsize=(8.5, 3.6))
names = list(speed)
ax.bar(names, [speed[n] for n in names], color=['#4a7ab5' if n.startswith('headless') else '#c98a3a' for n in names])
ax.axhline(1.0, color='k', ls='--', lw=1, label='real time')
ax.set_ylabel('sim s per wall s (uncapped)')
ax.tick_params(axis='x', labelsize=7, rotation=25)
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(R / 'reports/2026-11-30 sim speed.png', dpi=120)
print('figures written')
