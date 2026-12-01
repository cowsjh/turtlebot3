"""Analysis of run.py weight: the real arm's joint stiffness from a known weight at the gripper.

At one pose the arm stops after approaching from both sides, without and with the weight. An approach against gravity
(lift) ends where the servo carries gravity plus the small lifting friction; one with gravity (back) where gear
friction carries part of it. Per joint and approach the weight's extra torque (URDF kinematics, the weight at
end_effector_link) over the extra position error is the servo's stiffness, Nm/rad, against ARM_STIFFNESS 18.9 from the
datasheet; and the extra current gives the torque per ampere against KT 1.78. With the stiffness, the URDF gravity
torque at the pose is checked against the torque the servo actually holds.
    python3 measure/scripts/weight.py measure/bags/<time>_weight [link5]   # link5: the weight hung at the wrist
"""
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

R = Path(__file__).resolve().parents[2]
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
ARM_STIFFNESS, KT = 18.9, 4.1 / 2.3  # sim/build_robot.py, exts/turtlebot.vopencr (datasheet)
CHAIN = ['link1', 'link2', 'link3', 'link4', 'link5', 'gripper_left_link', 'gripper_right_link', 'end_effector_link']


def _vec(e, key='xyz'):
    return np.array([float(x) for x in e.get(key, '0 0 0').split()]) if e is not None else np.zeros(3)


def _rot(axis, q):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * k @ k


def frames(q):
    """Link frames (rotation, origin) in link1's frame for joint1-4 = q (all URDF origins here have rpy 0)."""
    u = ET.parse(R / 'model/turtlebot.urdf').getroot()
    by_child = {j.find('child').get('link'): j for j in u.findall('joint')}
    out = {'link1': (np.eye(3), np.zeros(3))}
    for link in CHAIN[1:]:
        j = by_child[link]
        rp, pp = out[j.find('parent').get('link')]
        r = rp @ _rot(_vec(j.find('axis')), q[JOINTS.index(j.get('name'))]) if j.get('name') in JOINTS else rp
        out[link] = (r, pp + rp @ _vec(j.find('origin')))
    return out, u, by_child


def torques(q, extra_kg=0.0, at='end_effector_link'):
    """Gravity torque about joint1-4 (Nm, + = toward the joint's positive direction): URDF links, and extra_kg at the
    origin of link `at` (end_effector_link: the gripper tip; link5: the wrist, on joint4's axis)."""
    f, u, by_child = frames(q)
    links = {l.get('name'): l for l in u.findall('link')}
    loads = []
    for name in CHAIN[1:-1]:
        inertial = links[name].find('inertial')
        r, p = f[name]
        loads.append((name, float(inertial.find('mass').get('value')), p + r @ _vec(inertial.find('origin'))))
    loads.append((at, extra_kg, f[at][1]))
    out = []
    for jn in JOINTS:
        child = next(c for c, j in by_child.items() if j.get('name') == jn)
        r, p = f[child]
        axis = r @ _vec(by_child[child].find('axis'))
        out.append(sum(np.dot(np.cross(c - p, [0, 0, -9.80665 * m]), axis)
                       for name, m, c in loads if CHAIN.index(name) >= CHAIN.index(child)))
    return np.array(out)


def main(run, at='end_effector_link'):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import analyze
    run = Path(run)
    msgs = analyze.read_bag(run / 'bag')
    js = [(t, dict(zip(m.name, m.position)), dict(zip(m.name, m.effort))) for t, m in msgs['/joint_states']]
    ts = np.array([t for t, _, _ in js])
    segs = json.loads((run / 'segments.json').read_text())
    kg = next((s['weight_g'] for s in segs if s.get('weight_g')), None)
    if not kg:
        sys.exit('no weight_g in segments.json (Enter skipped it): rerun, or add "weight_g" to the weight segments')
    kg /= 1000.0
    pose = segs[0]['target']
    hold = {}  # (load, approach) -> list of (error rad per joint, current A per joint)
    for s in segs:
        k = (ts > s['end'] - 1.0) & (ts < s['end'])  # the last second of the hold
        e = np.array([[s['target'][i] - js[n][1][j] for i, j in enumerate(JOINTS)] for n in np.where(k)[0]]).mean(0)
        c = np.array([[js[n][2][j] for j in JOINTS] for n in np.where(k)[0]]).mean(0)
        hold.setdefault((s['load'], s['approach']), []).append((e, c))
    g0, g1 = torques(pose), torques(pose, kg, at)
    print(f'pose {pose}, weight {kg * 1e3:.0f} g at {at}')
    print(f'URDF gravity torque {np.round(g0, 3).tolist()} Nm, the weight adds {np.round(g1 - g0, 3).tolist()} Nm')
    for approach in ('lift', 'back'):
        (e0, c0), (e1, c1) = (np.mean(hold[(load, approach)], axis=0) for load in ('none', 'weight'))
        print(f'\n{approach} approach (n {len(hold[("none", approach)])}/{len(hold[("weight", approach)])}):')
        for i, j in enumerate(JOINTS[1:], 1):
            de, dc, dt = e1[i] - e0[i], c1[i] - c0[i], g1[i] - g0[i]
            if abs(dt) < 0.02:  # the weight barely loads this joint (e.g. joint4 with it at the wrist)
                print(f'  {j}: error {math.degrees(e0[i]):+.2f} -> {math.degrees(e1[i]):+.2f} deg, the weight adds '
                      f'{dt:+.3f} Nm: too little to measure')
                continue
            k = -dt / de if abs(de) > 1e-4 else float('nan')  # the servo error grows against the load: e = -tau / K
            print(f'  {j}: error {math.degrees(e0[i]):+.2f} -> {math.degrees(e1[i]):+.2f} deg, current {c0[i]:+.3f} -> '
                  f'{c1[i]:+.3f} A | stiffness {k:.1f} Nm/rad ({k / ARM_STIFFNESS:.2f} x {ARM_STIFFNESS}), '
                  f'torque/current {abs(dt / dc) if abs(dc) > 1e-3 else float("nan"):.2f} Nm/A ({KT:.2f}) | '
                  f'held by the servo without the weight {-k * e0[i]:+.3f} Nm vs URDF gravity {g0[i]:+.3f}')


if __name__ == '__main__':
    if len(sys.argv) in (2, 3):
        main(*sys.argv[1:])
    else:
        for q in ([0, 0, 0, 0], [0, 0.4, -0.4, 0], [0, 0.6, -0.6, 0], [0, 0.8, -0.6, -0.2]):
            print(q, np.round(torques(q), 3), 'weight 0.091 kg adds', np.round(torques(q, 0.091) - torques(q), 3))
