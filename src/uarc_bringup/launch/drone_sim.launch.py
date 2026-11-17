"""Drone UARC stack. PX4 SITL + Gazebo + MicroXRCEAgent are started separately by
scripts/run_drone_sim.sh (PX4 owns its Gazebo instance and low-level control).

ros2 launch uarc_bringup drone_sim.launch.py [mission:=true] [perception:=false]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bring = get_package_share_directory('uarc_bringup')
    drone = Node(package='uarc_drone', executable='drone_adapter', output='screen')
    mission = Node(package='uarc_core', executable='mission_manager', output='screen',
                   parameters=[os.path.join(bring, 'config', 'drone_mission.yaml'),
                               {'auto_start': LaunchConfiguration('mission')}])
    perception = Node(package='uarc_perception', executable='perception_node', output='screen',
                      condition=IfCondition(LaunchConfiguration('perception')),
                      parameters=[os.path.join(bring, 'config', 'perception.yaml'),
                                  {'image_topic': LaunchConfiguration('image_topic')}])
    mode = Node(package='uarc_core', executable='mode_manager', output='screen',
                parameters=[{'initial_mode': PythonExpression(
                    ["'AUTONOMOUS' if '", LaunchConfiguration('mission'), "' == 'true' else '", LaunchConfiguration('initial_mode'), "'"])}])
    return LaunchDescription([
        DeclareLaunchArgument('initial_mode', default_value='HOLD', description='HOLD | MANUAL | AUTONOMOUS (mission:=true forces AUTONOMOUS)'),
        DeclareLaunchArgument('mission', default_value='false'),
        DeclareLaunchArgument('perception', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='/drone/camera/image_raw'),
        drone, mission, mode, perception,
    ])
