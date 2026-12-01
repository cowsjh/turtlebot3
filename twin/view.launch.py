"""Live view of the real robot and its twin, in the real robot's ROS domain (source ~/autobot_env first):
a robot_state_publisher for the twin (frame prefix twin/, joint states from /twin/joint_states, which twin/parallel.py
publishes), foxglove_bridge (ws://localhost:8765, layout twin/foxglove_layout.json) and, with rviz:=true, RViz
(twin/twin.rviz). The real robot's own robot_state_publisher runs in its bringup.
    ros2 launch twin/view.launch.py [rviz:=true]
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent


def generate_launch_description():
    urdf = Path(get_package_share_directory('turtlebot_description')) / 'urdf' / 'turtlebot.urdf'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace='twin', output='screen',
             parameters=[{'robot_description': urdf.read_text(), 'frame_prefix': 'twin/'}],
             remappings=[('joint_states', '/twin/joint_states')]),
        Node(package='foxglove_bridge', executable='foxglove_bridge', output='screen',
             parameters=[{'port': 8765, 'address': '0.0.0.0'}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(HERE / 'twin.rviz')], output='screen',
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
