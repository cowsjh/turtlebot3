"""Headless (or windowed) run: enable the turtlebot.vopencr and turtlebot.sensors extensions, open sim/scene.usda,
Play at real time. The extensions do the rest (virtual OpenCR on /tmp/vopencr; /scan and /camera/* on ROS). In the
GUI the same is: Window > Extensions > add the folder exts/, enable "TurtleBot virtual OpenCR" and "TurtleBot sensor
drivers", open sim/scene.usda, Play. Start Isaac from a shell that sourced ROS 2 Lyrical (rclpy for the sensors).

  source /opt/ros/lyrical/setup.bash
  ~/IsaacSim_venv/bin/python sim/run_isaac.py [--headless]
  # then, after the board boots, the SBC-side ROS stack on /tmp/vopencr (README: interface table)

  --shadow: digital shadow of the real robot instead (twin/README.md): no virtual OpenCR; turtlebot.shadow makes the
  asset follow the real /joint_states and /odom, the sensors publish under /twin. Start it in the real robot's ROS
  domain: source ~/autobot_env first.
"""
import argparse
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--scene', type=Path, default=HERE / 'scene.usda')
parser.add_argument('--headless', action='store_true')
parser.add_argument('--fast', action='store_true',
                    help='no real-time cap: the robot side runs on /clock, so a run (data collection) can go faster')
parser.add_argument('--lift', action='store_true', help='hold the robot 5 cm up (wheels off the floor), as on a box')
parser.add_argument('--shadow', action='store_true', help='follow the real robot (turtlebot.shadow), sensors under /twin')
parser.add_argument('--command-delay', type=float, default=0.0, metavar='S',
                    help='servo setpoints applied this late (s): the Wi-Fi and Pi link of the real robot, ~0.025')
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': args.headless, 'disable_viewport_updates': args.headless})  # headless: only the sensors render
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402

import carb.settings  # noqa: E402
settings = carb.settings.get_settings()
manager = omni.kit.app.get_app().get_extension_manager()
manager.add_path(str(HERE.parent / 'exts'))
settings.set_float('/exts/turtlebot.vopencr/command_delay_s', args.command_delay)
if args.shadow:  # beside the real drivers in the real robot's domain: /twin/scan, /twin/camera/..., /twin/clock
    settings.set_string('/exts/turtlebot.sensors/namespace', '/twin')
for ext in ('turtlebot.shadow' if args.shadow else 'turtlebot.vopencr', 'turtlebot.sensors'):
    manager.set_extension_enabled_immediate(ext, True)
try:
    if not omni.usd.get_context().open_stage(str(args.scene)):
        raise RuntimeError(f'cannot open {args.scene}')
    # Viewport clicks pass through the floor (session-only; Stage window selection still works).
    omni.usd.get_context().set_pickable('/World/Environment/GroundPlane', False)
    from isaacsim.core.rendering_manager import RenderingManager
    if args.lift:  # a fixed joint to the world at the base, 5 cm up (as sim/checks/wheels.py LIFT=1)
        from pxr import Gf, Usd, UsdGeom, UsdPhysics
        stage = omni.usd.get_context().get_stage()
        base = next(p for p in Usd.PrimRange(stage.GetPrimAtPath('/World/Robot')) if p.GetName() == 'base_footprint')
        op = next(o for o in UsdGeom.Xformable(stage.GetPrimAtPath('/World/Robot')).GetOrderedXformOps()
                  if o.GetOpName() == 'xformOp:translate')
        op.Set(op.Get() + Gf.Vec3d(0, 0, 0.05))
        joint = UsdPhysics.FixedJoint.Define(stage, '/World/lift_joint')
        joint.CreateBody1Rel().SetTargets([base.GetPath()])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*UsdGeom.XformCache().GetLocalToWorldTransform(base).ExtractTranslation()))
    # One app update = 10 ms of physics (two 200 Hz steps, physxScene:timeStepsPerSecond), the period of the board
    # and of ros2_control. Everything robot-side runs on that physics time (/clock, use_sim_time), so a slow update
    # (GUI, cameras) slows the run down but does not change the robot's timing.
    if args.shadow:  # nothing to simulate (the real state is written in): physics and updates at 60 Hz, enough for
        # the 30 Hz camera and the 10 Hz LiDAR, a third of the 200 Hz cost of moving links into Fabric and the renderer
        from pxr import UsdPhysics
        stage = omni.usd.get_context().get_stage()
        scene = next(p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene))
        scene.GetAttribute('physxScene:timeStepsPerSecond').Set(60)
        RenderingManager.set_dt(1.0 / 60)
    else:
        RenderingManager.set_dt(0.01)
    # Physics writes poses to Fabric, which the renderer and the sensors read, instead of to USD: ~0.7 ms an update
    # less for the awake robot (USD prims keep their authored poses while playing)
    from isaacsim.core.simulation_manager import SimulationManager
    SimulationManager.enable_fabric(True)
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    t_wall = time.monotonic()
    t_log = (0.0, 0.0)
    while app.is_running():
        app.update()
        # the board clock (turtlebot.vopencr): unlike the timeline's time it does not go back on Stop -> Play
        sim_t = settings.get('/turtlebot/sim_time')  # the shadow has no board: the timeline's time
        sim_t, wall_t = float(sim_t if sim_t is not None else timeline.get_current_time()), time.monotonic() - t_wall
        ahead = sim_t - wall_t
        if ahead > 0 and not args.fast:  # at most real time by default: people watch on the wall clock
            time.sleep(ahead)
        if wall_t - t_log[1] >= 10.0:  # below 1.0 the whole robot side (on /clock) runs that much slower
            print(f'[run_isaac] real-time factor {(sim_t - t_log[0]) / (wall_t - t_log[1]):.2f}', flush=True)
            t_log = (sim_t, wall_t)
finally:
    app.close()
