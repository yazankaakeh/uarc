"""Rover simulation: Gazebo Harmonic world + ros_gz bridge + UARC rover stack.

ros2 launch uarc_bringup rover_sim.launch.py [headless:=true] [mission:=true] [perception:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    sim = get_package_share_directory('uarc_simulation')
    bring = get_package_share_directory('uarc_bringup')
    world = os.path.join(sim, 'worlds', 'uarc_rover_world.sdf')
    headless = LaunchConfiguration('headless')
    use_sim_time = {'use_sim_time': True}

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': PythonExpression(
            ["'-r -s " + world + "' if '", headless, "' == 'true' else '-r " + world + "'"]),
            'on_exit_shutdown': 'true'}.items())

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='uarc_gz_bridge',
                  parameters=[{'config_file': os.path.join(sim, 'config', 'rover_bridge.yaml')},
                              use_sim_time], output='screen')
    # localization:=ground_truth (default, simulation assumption) | wheel_odom (DiffDrive odometry)
    rover = Node(package='uarc_rover', executable='rover_adapter', output='screen',
                 parameters=[use_sim_time, {'odom_topic': PythonExpression(
                     ["'/ground_truth/odom' if '", LaunchConfiguration('localization'),
                      "' == 'ground_truth' else '/odom'"])}])
    def perception_node(context):
        # YOLO lives in the UARC venv (~/uarc_ws/.venv); expose its site-packages only to this node
        backend = LaunchConfiguration('backend').perform(context)
        env = {}
        venv_site = os.path.expanduser('~/uarc_ws/.venv/lib/python3.12/site-packages')
        if backend == 'yolo' and os.path.isdir(venv_site):
            env['PYTHONPATH'] = venv_site + os.pathsep + os.environ.get('PYTHONPATH', '')
        return [Node(package='uarc_perception', executable='perception_node', output='screen',
                     condition=IfCondition(LaunchConfiguration('perception')), additional_env=env,
                     parameters=[os.path.join(bring, 'config', 'perception.yaml'), use_sim_time,
                                 {'backend': backend,
                                  'yolo_weights': LaunchConfiguration('yolo_weights').perform(context)}])]
    perception = OpaqueFunction(function=perception_node)
    mission = Node(package='uarc_core', executable='mission_manager', output='screen',
                   parameters=[os.path.join(bring, 'config', 'rover_mission.yaml'), use_sim_time,
                               {'auto_start': LaunchConfiguration('mission')}])
    mode = Node(package='uarc_core', executable='mode_manager', output='screen',
                parameters=[use_sim_time, {'initial_mode': PythonExpression(
                    ["'AUTONOMOUS' if '", LaunchConfiguration('mission'), "' == 'true' else '", LaunchConfiguration('initial_mode'), "'"])}])
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('initial_mode', default_value='HOLD', description='HOLD | MANUAL | AUTONOMOUS (mission:=true forces AUTONOMOUS)'),
        DeclareLaunchArgument('mission', default_value='false', description='auto-start demo mission'),
        DeclareLaunchArgument('perception', default_value='true'),
        DeclareLaunchArgument('backend', default_value='color', description='color | yolo'),
        DeclareLaunchArgument('yolo_weights', default_value=os.path.expanduser('~/uarc_ws/models/yolo11n.pt')),
        DeclareLaunchArgument('localization', default_value='ground_truth',
                              description='ground_truth | wheel_odom'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(sim, 'models')),
        gz, bridge, rover, perception, mission, mode,
    ])
