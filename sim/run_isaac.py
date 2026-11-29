"""Headless (or windowed) run: enable the turtlebot.vopencr and turtlebot.sensors extensions, open sim/scene.usda,
Play at real time. The extensions do the rest (virtual OpenCR on /tmp/vopencr; /scan and /camera/* on ROS). In the
GUI the same is: Window > Extensions > add the folder exts/, enable "TurtleBot virtual OpenCR" and "TurtleBot sensor
drivers", open sim/scene.usda, Play. Start Isaac from a shell that sourced ROS 2 Lyrical (rclpy for the sensors).

  source /opt/ros/lyrical/setup.bash
  ~/IsaacSim_venv/bin/python sim/run_isaac.py [--headless]
  # then, after the board boots, the SBC-side ROS stack on /tmp/vopencr (README: interface table)
"""
import argparse
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--scene', type=Path, default=HERE / 'scene.usda')
parser.add_argument('--headless', action='store_true')
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': args.headless})
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402

manager = omni.kit.app.get_app().get_extension_manager()
manager.add_path(str(HERE.parent / 'exts'))
for ext in ('turtlebot.vopencr', 'turtlebot.sensors'):
    manager.set_extension_enabled_immediate(ext, True)
try:
    if not omni.usd.get_context().open_stage(str(args.scene)):
        raise RuntimeError(f'cannot open {args.scene}')
    # Viewport clicks pass through the floor (session-only; Stage window selection still works).
    omni.usd.get_context().set_pickable('/World/Environment/GroundPlane', False)
    from isaacsim.core.rendering_manager import RenderingManager
    # One app update = one physics step (physxScene:timeStepsPerSecond, 120 Hz): the board reads the servos every
    # 10 ms on the wall clock, and two steps per 33 ms frame left it a state that changed only every 33 ms. The
    # cameras still publish at their ros:rate (turtlebot.sensors), but render every update.
    from pxr import UsdPhysics
    stage = omni.usd.get_context().get_stage()
    scene = next(p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene))
    RenderingManager.set_dt(1.0 / scene.GetAttribute('physxScene:timeStepsPerSecond').Get())
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    t_wall = time.monotonic()
    while app.is_running():
        app.update()
        ahead = timeline.get_current_time() - (time.monotonic() - t_wall)
        if ahead > 0:  # the board runs on the wall clock like the real one: keep physics at real time
            time.sleep(ahead)
finally:
    app.close()
