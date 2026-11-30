"""Kit extension: the virtual OpenCR's hardware is the Isaac articulation.

Power on at the first physics step after Play (the servos start where the joints are), then every physics step:
servo setpoints (firmware + XM430 profiles in libvopencr.so) -> joint drive targets, joint state -> servos,
the asset's IsaacImuSensor -> the ICM-20648 chip.
Stop leaves the board powered like the real one; the next Play re-syncs the servos to the reset pose.
The SBC side: ros2 launch turtlebot_bringup robot.launch.py mode:=virtual (port: the setting
exts."turtlebot.vopencr".port, default /tmp/vopencr = the launch default for mode:=virtual).
"""
import math

import carb
import numpy as np
import omni.ext
import omni.physx
import omni.timeline
import omni.usd
from pxr import Usd, UsdPhysics

from .native import Board

WHEELS = ['wheel_left_joint', 'wheel_right_joint']
ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
# Gripper servo angle -> finger travel (one finger) and the finger position at servo angle 0, as the plugin has them:
# caliper gaps between the pads (measure/, 2026-11-30) are the URDF's (2 (joint + 9.8 mm)) less 6.6 mm from 0.010 to
# 0.025 m. ponytail: one offset; the real gap stays wider below joint 0.002 (15 mm at the closed stop).
GRIPPER_M_PER_RAD, GRIPPER_ZERO_M = -0.015, -0.0033
G = 9.80665
GRIPPER_N_PER_A = 73.5  # finger force per servo current, grip test 2026-10-28 (see build_robot.py)
KT = 4.1 / 2.3  # Nm/A at the output shaft, XM430-W350 stall torque / stall current at 12 V (e-Manual)
# Wheel servo velocity PI: the asset's velocity drive is the P term (sim/build_robot.py WHEEL_DAMPING); this is the I
# term, a torque on the lag of the wheel's multi-turn angle behind the integral of the command. It keeps the commanded
# speed under load and the robot still when the arm swings (sim/checks/wheels.py: 2.1 mm of travel while the arm
# reaches out and back; without it the robot rolled). 0.02 Nm/rad: the real lifted wheels do not overshoot (cmd_vel
# steps, ramps and sines, 2026-11-30); the lifted sim wheel overshoots 2 % (0.05: 5 %, 0.01: 1.3 % but 0.957 of the
# speed on the floor). An effort, not a drive position target: Isaac wraps the wheel angle to +-pi, and a target
# across the wrap kicked the wheel to 1.8 x its speed once a turn.
WHEEL_I_STIFFNESS = 0.02  # Nm/rad
WHEEL_MAX_EFFORT = 3.0  # Nm, the drive's cap (XM430-W210 stall)
# Arm gear friction as an explicit effort (joint1-4). PhysX joint friction cannot stand in for it: it acts against the
# drive, not the motion, so on a gravity-loaded joint it adds to gravity and the arm sags more (friction probe,
# 2026-11-29). The real gears' friction is directional (the "directional" model of Duclusaud et al. 2024,
# arXiv 2410.08650) and scales with the gravity load: when gravity back-drives the joint the gears hold 0.73-1.0 x the
# gravity torque at rest and ~0.48 x while moving; when the servo lifts there is little (0.17 x at rest, 0.04 x moving;
# means over joint2-4). From the real creeps and sweeps (Present Current x Kt 1.78) against the URDF gravity with the
# moved link5 COM (reports/2026-11-30 arm gear friction.md). (static, sliding) x |gravity torque|, plus a constant
# (joint1 has no load):
ARM_FRICTION_BACK = (0.85, 0.48)
ARM_FRICTION_LIFT = (0.17, 0.04)
ARM_FRICTION_C = (0.015, 0.01)  # Nm
ARM_STICK_VEL = 0.01  # rad/s: a slipping joint slower than this sticks again
# The stick spring: stiff against the servo's 18.9 Nm/rad (0.1 deg at the limit) and inside the explicit-step limits of
# the lightest joint (armature 0.0055 kg m^2 at 200 Hz: stiffness < 880, damping < 2.2)
ARM_STICK_STIFFNESS = 100.0  # Nm/rad
ARM_STICK_DAMPING = 0.3  # Nm s/rad
SIM_TIME = '/turtlebot/sim_time'  # carb setting: physics time after the step in progress, read by turtlebot.sensors


class Plant:
    """Isaac access for the servos and the IMU chip (the only part of the board that is not firmware).
    The IMU chip reads the robot asset's IsaacImuSensor prim (imu_link/imu, payloads/sensors.usda)."""

    def __init__(self, body, imu_path):
        from isaacsim.sensors.experimental.physics import IMUSensor
        self.body, self.imu = body, IMUSensor(imu_path)
        # ICM-20648 noise from the prim's noise:* attributes (payloads/sensors.usda): white noise every sample, a bias per
        # board power-on (set by the extension through draw_bias, so it survives Stop/Play like the real chip's)
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(imu_path)
        get = lambda name: float(prim.GetAttribute(name).Get() or 0.0) if prim.HasAttribute(name) else 0.0  # noqa: E731
        self.gyro_std, self.acc_std = math.radians(get('noise:gyro_std_dps')), get('noise:accel_std_g') * G
        self.gyro_bias_std, self.acc_bias_std = math.radians(get('noise:gyro_bias_dps')), get('noise:accel_bias_g') * G
        self.rng = np.random.default_rng()
        self.bias = (np.zeros(3), np.zeros(3))
        names = list(body.dof_names)
        self.wi = [names.index(n) for n in WHEELS]
        self.ai = [names.index(n) for n in ARM]
        self.wheel_dofs, self.arm_dofs = body.get_dof_indices(WHEELS), body.get_dof_indices(ARM)
        self.joint_dofs = body.get_dof_indices(ARM[:4])
        self.wheel_raw, self.wheel_turns = None, None  # multi-turn wheel encoder (Isaac wraps the angle)
        # Servo Present Current = the implicit PD drive's effort / KT, recomputed from the gains (the tensor API only
        # reports applied efforts, not drive forces). ponytail: wheels report 0 A (the HAL takes arm currents only).
        kp, kd = body.get_dof_gains(dof_indices=self.arm_dofs)
        self.kp, self.kd = kp.numpy()[0], kd.numpy()[0]
        self.max_effort = body.get_dof_max_efforts(dof_indices=self.arm_dofs).numpy()[0]
        self.arm_target = self.step_target = None  # step_target: the target the last physics step ran on
        self.arm_q = self.arm_qd = None  # arm joint positions at the previous step, for the velocity
        self.anchor = self.slipping = None  # gear friction state (arm_friction)
        # Gravity compensation forces: a floating base puts the 6 root-wrench columns first
        width = body.get_dof_gravity_compensation_forces().numpy().shape[1]
        self.gravity_cols = [i + width - len(names) for i in self.ai[:4]]
        self.torque = [1] * 7  # Torque Enable of the 7 servos as the drives have it (the asset starts holding)
        self.wheel_kd = body.get_dof_gains(dof_indices=self.wheel_dofs)[1].numpy()[0]
        self.wheel_ref = None  # integral of the wheel velocity commands [rad, multi-turn]: the servo's I-term target

    def draw_bias(self):
        return self.rng.normal(0, self.gyro_bias_std, 3), self.rng.normal(0, self.acc_bias_std, 3)

    def servo_angles(self, pos):
        return [float(pos[i]) for i in self.ai[:4]] + [(float(pos[self.ai[4]]) - GRIPPER_ZERO_M) / GRIPPER_M_PER_RAD]

    def apply(self, wheel_vel, servo_pos, torque, dt):
        if list(torque) != self.torque:  # Torque Enable 0: no position hold, the arm sags
            self.torque = list(torque)
            on = np.array(self.torque, dtype=float) > 0
            # The damping stays: it stands in for the 353:1 gear train, which a powered-off arm has to back-drive
            # (without it joint1 swung to its limit). The wheels coast.
            self.body.set_dof_gains(0.0, self.wheel_kd * on[:2], dof_indices=self.wheel_dofs, update_default_gains=False)
            self.body.set_dof_gains(self.kp * on[2:], self.kd, dof_indices=self.arm_dofs, update_default_gains=False)
        self.step_target = self.arm_target  # this callback runs before the step: measure() sees the previous one
        self.arm_target = np.array(list(servo_pos[:4]) + [servo_pos[4] * GRIPPER_M_PER_RAD + GRIPPER_ZERO_M])
        # Wheel servo velocity PI: the drive's velocity target (P) plus the I term on the multi-turn count. Torque
        # off (or before the first state) the integral starts again from where the wheel is.
        if self.wheel_ref is None or not all(self.torque[:2]):
            self.wheel_ref = list(self.wheel_turns) if self.wheel_turns is not None else None
        if self.wheel_ref is not None:
            self.wheel_ref = [r + v * dt for r, v in zip(self.wheel_ref, wheel_vel)]
            on = [bool(t) for t in self.torque[:2]]
            effort = [float(np.clip(WHEEL_I_STIFFNESS * (r - t), -WHEEL_MAX_EFFORT, WHEEL_MAX_EFFORT)) * o
                      for r, t, o in zip(self.wheel_ref, self.wheel_turns, on)]
            self.body.set_dof_efforts(effort, dof_indices=self.wheel_dofs)
        self.body.set_dof_velocity_targets(list(wheel_vel), dof_indices=self.wheel_dofs)
        self.body.set_dof_position_targets(list(self.arm_target), dof_indices=self.arm_dofs)
        if self.arm_q is not None:
            self.body.set_dof_efforts(self.arm_friction(), dof_indices=self.joint_dofs)

    def arm_friction(self):
        """Gear friction on joint1-4, an elasto-plastic (stick anchor) model: the gears hold the joint at an anchor
        through a stiff spring capped at the static limit; past it the joint slips and the anchor trails it at the
        sliding limit until the joint stops again. A sign(velocity) switch chattered at 0.1 rad/s here (low inertia,
        explicit effort at 200 Hz) around the frictionless sag. The limit on the side that holds the joint up against
        gravity is the back-drive one, on the other side the lift one. Also with the torque off: the gears are still
        there."""
        q, qd = self.arm_q[:4], self.arm_qd[:4]
        gravity = self.body.get_dof_gravity_compensation_forces(dof_indices=self.gravity_cols).numpy()[0]
        if self.anchor is None:
            self.anchor, self.slipping = q.copy(), np.zeros(4, bool)
        self.slipping &= np.abs(qd) >= ARM_STICK_VEL
        spring = ARM_STICK_STIFFNESS * (self.anchor - q) - ARM_STICK_DAMPING * qd

        def limit(slipping):
            back = np.where(slipping, ARM_FRICTION_BACK[1], ARM_FRICTION_BACK[0])
            lift = np.where(slipping, ARM_FRICTION_LIFT[1], ARM_FRICTION_LIFT[0])
            c = np.where(slipping, ARM_FRICTION_C[1], ARM_FRICTION_C[0])
            holding = np.sign(spring) == np.sign(gravity)  # friction pushing the way the servo holds gravity
            return c + np.where(holding, back, lift) * np.abs(gravity)

        self.slipping |= np.abs(spring) > limit(self.slipping)
        cap = limit(self.slipping)
        friction = np.clip(spring, -cap, cap)
        self.anchor = np.where(np.abs(spring) > cap, q + (friction + ARM_STICK_DAMPING * qd) / ARM_STICK_STIFFNESS,
                               self.anchor)
        return [float(f) for f in friction]

    def measure(self, dt):
        pos = self.body.get_dof_positions().numpy()[0]
        vel = self.body.get_dof_velocities().numpy()[0]
        imu = self.imu.get_data()  # specific force (+g up at rest) and angular velocity in imu_link
        gyro = imu['angular_velocity'].astype(float) + self.bias[0] + self.rng.normal(0, self.gyro_std, 3)
        acc = imu['linear_acceleration'].astype(float) + self.bias[1] + self.rng.normal(0, self.acc_std, 3)
        raw = [float(pos[i]) for i in self.wi]
        if self.wheel_turns is None:
            self.wheel_turns = raw
        else:  # the servo counts every turn: add the step change, wrapped to (-pi, pi]
            self.wheel_turns = [t + (r - p0 + math.pi) % (2 * math.pi) - math.pi
                                for t, r, p0 in zip(self.wheel_turns, raw, self.wheel_raw)]
        self.wheel_raw = raw
        # Arm velocity from the position change over the step, as the servo's encoder gives it: PhysX reports a
        # velocity on a gravity-loaded joint at rest (joint3 at stow -0.12 rad/s, position constant; 2026-11-29),
        # which would show in /joint_states and, through the damping term, cut the current by 25 %.
        q = pos[self.ai].astype(float)
        qd = np.zeros_like(q) if self.arm_q is None or dt <= 0 else (q - self.arm_q) / dt
        self.arm_q, self.arm_qd = q, qd
        jv = [float(v) for v in qd]
        target = q if self.step_target is None else self.step_target
        effort = np.clip(self.kp * (target - q) - self.kd * qd, -self.max_effort, self.max_effort)
        effort = effort * (np.array(self.torque[2:]) > 0)  # torque off: no current
        current = effort / KT
        # Gripper: same N/A as the asset's force cap (build_robot.py GRIPPER_MAX_FORCE), so the cap reads as Goal Current
        current[4] = effort[4] * math.copysign(1.0, GRIPPER_M_PER_RAD) / GRIPPER_N_PER_A
        return dict(current=list(current), wheel_pos=list(self.wheel_turns), wheel_vel=[float(vel[i]) for i in self.wi],
                    joint_pos=self.servo_angles(pos), joint_vel=jv[:4] + [jv[4] / GRIPPER_M_PER_RAD],
                    gyro=list(gyro), acc=list(acc))


def find_robot():
    """(articulation, IMU prim path) of the first articulation with the turtlebot joints, or None."""
    from isaacsim.core.experimental.prims import Articulation
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return None
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            body = Articulation(str(prim.GetPath()))
            if all(n in body.dof_names for n in WHEELS + ARM):
                imu = next((p for p in Usd.PrimRange(prim) if p.GetTypeName() == 'IsaacImuSensor'), None)
                if imu is None:
                    carb.log_error(f'[turtlebot.vopencr] no IsaacImuSensor under {prim.GetPath()}: rebuild the asset')
                    return None
                return body, str(imu.GetPath())
    return None


class VirtualOpenCRExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self.port = carb.settings.get_settings().get('/exts/turtlebot.vopencr/port') or '/tmp/vopencr'
        self.board, self.plant, self.last_time, self.imu_bias = None, None, -1.0, None
        # The stage is searched once per run (Play from Stop) and stage, not every physics step: a scene without the
        # robot costs nothing after the first step.
        self.run, self.searched, self.not_ready, self.plant_turns = 0, None, 0, None
        # Physics time since the extension started, never reset (Stop -> Play keeps counting): the board's clock, so
        # the firmware runs on sim time like the SBC with use_sim_time (turtlebot.sensors publishes it as /clock).
        self.sim_time = 0.0
        carb.settings.get_settings().set_float(SIM_TIME, 0.0)
        self.timeline = omni.timeline.get_timeline_interface()
        self.sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self.on_step)
        carb.log_info(f'[turtlebot.vopencr] waiting for Play, then powering the board on {self.port}')

    def on_step(self, dt):
        t, self.sim_time = self.sim_time, self.sim_time + dt  # this callback runs before the step: state at t
        carb.settings.get_settings().set_float(SIM_TIME, self.sim_time)
        try:
            now = self.timeline.get_current_time()
            if now < self.last_time:  # Stop -> Play reset the stage: a new run
                self.run += 1
                self.plant_turns = self.plant.wheel_turns if self.plant is not None else self.plant_turns
                self.plant = None
            self.last_time = now
            if self.plant is None:
                key = (omni.usd.get_context().get_stage_id(), self.run)
                if key != self.searched:
                    self.attach(key)
                return
            wheels, servos, torque = self.board.targets()
            self.plant.apply(wheels, servos, torque, dt)
            self.board.set_state(**self.plant.measure(dt))
            self.board.set_time(t)
        except Exception as e:  # never break the physics loop
            carb.log_error(f'[turtlebot.vopencr] {e}')
            self.plant = None

    def attach(self, key):
        try:
            found = find_robot()
            plant = Plant(*found) if found is not None else None
            if plant is not None:  # the chip's bias is fixed at power-on: draw it with the board, keep it across runs
                self.imu_bias = self.imu_bias if self.board is not None else plant.draw_bias()
                plant.bias = self.imu_bias
            state = plant.measure(0.0) if plant is not None else None
        except Exception:  # right after Play the physics view is not ready yet: try again next step (bounded)
            self.not_ready += 1
            if self.not_ready > 60:
                self.searched, self.not_ready = key, 0
            return
        self.searched, self.not_ready = key, 0
        if plant is None:  # no robot in this stage: nothing to do until the next run or stage
            return
        if self.plant_turns is not None:  # Stop -> Play: the servos' multi-turn counts do not jump back
            plant.wheel_turns = state['wheel_pos'] = list(self.plant_turns)
        self.plant = plant
        if self.board is None:
            self.board = Board(self.port, state['joint_pos'])
            print(f'[turtlebot.vopencr] board powered on: {self.port} (firmware boots in ~8 s)', flush=True)
        self.board.set_state(**state)
        self.board.resync()

    def on_shutdown(self):
        self.sub = None
        if self.board is not None:
            self.board.stop()
            self.board = None
