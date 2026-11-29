"""Controllers and drivers of the robot. mode:=hardware is the real robot (OpenCR on /dev/ttyACM0, LiDAR, D435);
mode:=virtual is the same OpenCR path against the virtual board of Isaac (/tmp/vopencr; Isaac publishes the LiDAR
and camera itself); mode:=mock replaces the board with mock_components (no hardware, no IMU)."""
from pathlib import Path
from xml.dom import minidom

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, \
    RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def drop_driver_frames(model, root='camera_link'):
    """Leave the frames below camera_link to realsense2_camera (factory-calibrated extrinsics), so each frame has one
    publisher. mode:=virtual and mock keep the URDF's nominal frames, the ones the Isaac camera is placed at."""
    robot = model.documentElement
    joints = [j for j in robot.childNodes if j.nodeName == 'joint']
    parent_of = {j.getElementsByTagName('child')[0].getAttribute('link'): j for j in joints}
    below = {c for c in parent_of if root in chain_up(c, parent_of)}
    for node in list(robot.childNodes):
        if (node.nodeName == 'link' and node.getAttribute('name') in below) or \
                (node.nodeName == 'joint' and node.getElementsByTagName('child')[0].getAttribute('link') in below):
            robot.removeChild(node)


def chain_up(link, parent_of):
    while link in parent_of:
        link = parent_of[link].getElementsByTagName('parent')[0].getAttribute('link')
        yield link


# Accelerometer offset of this robot's OpenCR (m/s^2), subtracted by turtlebot_hardware in mode:=hardware: the mean of
# two readings 180 deg apart on a level table (2026-11-29), which cancels the table tilt (0.05 deg); z is the excess
# over 9.80665. The firmware calibrates only the gyro. Measure again for another board.
IMU_ACCEL_BIAS = '0.157 -0.086 0.633'


def stow_goal(seconds=5):
    """FollowJointTrajectory goal to the SRDF group_state "stow" (the start pose of the Isaac asset)."""
    srdf = minidom.parse(str(Path(share('turtlebot_bringup')) / 'config/turtlebot.srdf'))
    state = next(g for g in srdf.getElementsByTagName('group_state') if g.getAttribute('name') == 'stow')
    joints = {j.getAttribute('name'): j.getAttribute('value') for j in state.getElementsByTagName('joint')}
    return (f"{{trajectory: {{joint_names: [{', '.join(joints)}], "
            f"points: [{{positions: [{', '.join(joints.values())}], time_from_start: {{sec: {seconds}}}}}]}}}}")


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    model = xacro.process_file(str(Path(share('turtlebot_description')) / 'urdf/turtlebot.urdf.xacro'), mappings={
        'mock': str(mode == 'mock').lower(),
        'opencr_port': arg('opencr_port') or {'virtual': '/tmp/vopencr'}.get(mode, '/dev/ttyACM0'),
        'imu_accel_bias': IMU_ACCEL_BIAS if mode == 'hardware' else '0 0 0',
    })
    if mode == 'hardware':
        drop_driver_frames(model)
    model = model.toxml()
    controllers_yaml = str(Path(share('turtlebot_bringup')) / 'config/controllers.yaml')
    controllers = ['joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller',
                   'profile_controller']
    if mode != 'mock':
        controllers.append('imu_broadcaster')
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(model, value_type=str)}]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[controllers_yaml]),
        spawner := Node(package='controller_manager', executable='spawner',
                        arguments=[*controllers, '--param-file', controllers_yaml, '--activate-as-group',
                                   '--switch-timeout', '120', '--controller-ros-args',
                                   '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom '
                                   '-r /imu_broadcaster/imu:=/imu']),
    ]
    if arg('stow').lower() == 'true':
        # once the controllers are up: the arm goes to stow over 5 s (the stack starts by holding the present pose)
        nodes.append(RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=[ExecuteProcess(
            cmd=['timeout', '30', 'ros2', 'action', 'send_goal', '/arm_controller/follow_joint_trajectory',
                 'control_msgs/action/FollowJointTrajectory', stow_goal()], output='screen')])))
    if mode == 'hardware':
        stereo = arg('stereo').lower() == 'true'
        nodes += [
            Node(package='coin_d4_driver', executable='single_coin_d4_node',
                 parameters=[{'port': arg('lidar_port'), 'frame_id': 'base_scan', 'baudrate': 230400, 'version': 4,
                              'topic_name': 'scan', 'reverse': False, 'warmup_time': 5}]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')),
                launch_arguments={
                    'camera_namespace': '', 'camera_name': 'camera', 'align_depth.enable': 'true',
                    'enable_sync': 'true',
                    'rgb_camera.color_profile': '640,480,30', 'depth_module.depth_profile': '640,480,30',
                    'depth_module.infra_profile': '640,480,30',
                    'enable_infra1': str(stereo).lower(), 'enable_infra2': str(stereo).lower(),
                    # emitter off: the IR pattern spoils stereo matching
                    'config_file': str(Path(share('turtlebot_bringup')) / 'config/d435_stereo.yaml') if stereo else "''",
                }.items()),
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'virtual', 'mock']),
        DeclareLaunchArgument('opencr_port', default_value='',
                              description='empty: /dev/ttyACM0, or /tmp/vopencr for mode:=virtual'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('stereo', default_value='false', description='D435 infra pair on, emitter off'),
        DeclareLaunchArgument('stow', default_value='true', description='move the arm to stow once the controllers are up'),
        OpaqueFunction(function=start),
    ])
