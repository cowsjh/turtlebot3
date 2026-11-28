"""MoveIt move_group (OMPL) for the arm, on the robot_description that robot.launch.py publishes."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    config_dir = Path(share('turtlebot_bringup')) / 'config'
    config = (MoveItConfigsBuilder('turtlebot3_manipulation', package_name='turtlebot_bringup')
              .robot_description(file_path=Path(share('turtlebot_description')) / 'urdf/turtlebot.urdf.xacro')
              .robot_description_semantic(file_path=config_dir / 'turtlebot.srdf')
              .planning_pipelines(pipelines=['ompl'])
              .to_moveit_configs().to_dict())
    config['publish_robot_description_semantic'] = True
    # MoveIt keeps controller callbacks alive during shutdown: keep their plugin loaded until rclcpp has destroyed them.
    plugin = Path(get_package_prefix('moveit_simple_controller_manager')) / 'lib/libmoveit_simple_controller_manager.so'
    preload = os.pathsep.join(filter(None, (str(plugin), os.environ.get('LD_PRELOAD'))))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='moveit_ros_move_group', executable='move_group', parameters=[config],
             additional_env={'LD_PRELOAD': preload}),
        Node(package='rviz2', executable='rviz2', parameters=[config], arguments=['-d', str(config_dir / 'moveit.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
