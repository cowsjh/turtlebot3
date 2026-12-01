"""Standalone Isaac probe of PhysX joint friction on the waffle-rmx52 arm (no ROS, no virtual OpenCR).
Per friction case: arm to stow, hold (drive effort at rest), then for joint2 and joint3 a 0.01 rad/s creep up and down
from rest; breakaway = drive effort when the joint has moved 2 ticks. Effort = kp (target - q) - kd qd, the same
formula the virtual OpenCR reports as current.
"""
import json
import sys

from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from pxr import Sdf, UsdPhysics  # noqa: E402

SCENE = '/home/sjh/waffle-rmx52/sim/scene.usda'
ARM = ['joint1', 'joint2', 'joint3', 'joint4']
STOW = np.array([0.0, -1.7191, 1.2303, 0.7583])
DT = 1.0 / 120
TICK = 2 * np.pi / 4096
CASES = {'none': {}, 'dyn_only': {'joint2': (0.15, 0.15), 'joint3': (0.17, 0.17)},
         'measured': {'joint2': (0.29, 0.15), 'joint3': (0.36, 0.17)}}

omni.usd.get_context().open_stage(SCENE)
stage = omni.usd.get_context().get_stage()
RenderingManager.set_dt(DT)
joints = {p.GetName(): p for p in stage.Traverse() if p.GetName() in ARM and p.IsA(UsdPhysics.RevoluteJoint)}
root = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
timeline = omni.timeline.get_timeline_interface()
results = {}

for case, friction in CASES.items():
    for name in ('joint2', 'joint3'):
        s, d = friction.get(name, (0.0, 0.0))
        for attr, v in (('staticFrictionEffort', s), ('dynamicFrictionEffort', d)):
            a = joints[name].GetAttribute(f'physxJointAxis:angular:{attr}')
            if not a:
                a = joints[name].CreateAttribute(f'physxJointAxis:angular:{attr}', Sdf.ValueTypeNames.Float)
            a.Set(v)
    timeline.play()
    app.update()
    from isaacsim.core.experimental.prims import Articulation
    body = Articulation(str(root.GetPath()))
    dofs = body.get_dof_indices(ARM)
    names = list(body.dof_names)
    ai = [names.index(n) for n in ARM]
    kp, kd = (g.numpy()[0] for g in body.get_dof_gains(dof_indices=dofs))

    def step(target):
        body.set_dof_position_targets(list(target), dof_indices=dofs)
        app.update()
        q = body.get_dof_positions().numpy()[0][ai].astype(float)
        qd = body.get_dof_velocities().numpy()[0][ai].astype(float)
        return q, kp * (target - q) - kd * qd

    q0, _ = step(body.get_dof_positions().numpy()[0][ai].astype(float))
    for k in range(1, 361):  # 3 s to stow
        q, e = step(q0 + (STOW - q0) * k / 360)
    drift = []
    for k in range(1200):  # 10 s hold: does the joint creep under a net torque below static friction?
        q, e = step(STOW)
        if k % 120 == 0:
            drift.append(round(float(np.degrees(q[2] - STOW[2])), 3))
    out = {'joint3_hold_deg_each_s': drift, 'stow_error_deg': np.degrees(q - STOW).round(3).tolist(), 'hold_effort': e.round(4).tolist()}
    for name in ('joint2', 'joint3'):
        i = ARM.index(name)
        for direction in (1, -1):
            for _ in range(120):
                q, e = step(STOW)
            start = q[i]
            brk = None
            n = int(3.0 / DT)
            for k in range(1, n + 1):
                t = STOW.copy()
                t[i] += direction * 0.03 * k / n
                q, e = step(t)
                if brk is None and (q[i] - start) * direction > 2 * TICK:
                    brk = float(e[i])
                    out.setdefault('creep_trace', {})[f'{name}{direction:+d}'] = [k * DT, float(np.degrees(q[i] - start))]
            for k in range(1, 121):  # back to stow in 1 s
                t = STOW.copy()
                t[i] += direction * 0.03 * (1 - k / 120)
                q, e = step(t)
            out[f'{name}_{"up" if direction > 0 else "down"}_breakaway'] = brk
        up, down = out[f'{name}_up_breakaway'], out[f'{name}_down_breakaway']
        if up is not None and down is not None:
            out[f'{name}_F_s'] = round((up - down) / 2, 4)
            out[f'{name}_gravity'] = round((up + down) / 2, 4)
    results[case] = out
    print(case, json.dumps(out), flush=True)
    timeline.stop()
    app.update()

print('RESULT', json.dumps(results), flush=True)
app.close()
sys.exit(0)
