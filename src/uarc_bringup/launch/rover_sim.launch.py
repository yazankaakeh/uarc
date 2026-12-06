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
from launch_ros.parameter_descriptions import ParameterValue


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
            ["('-r -s ' if '", headless, "' == 'true' else '-r ') + '" + world[:-4] +
             "' + ('_360' if '", LaunchConfiguration('cameras'), "' == '4' else '') + '.sdf'"]),
            'on_exit_shutdown': 'true'}.items())

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='uarc_gz_bridge',
                  parameters=[{'config_file': os.path.join(sim, 'config', 'rover_bridge.yaml')},
                              use_sim_time], output='screen')
    # cameras:=4 -> 360-degree rig: three more 90-degree cameras bridged from Gazebo
    bridge360 = Node(package='ros_gz_bridge', executable='parameter_bridge', name='uarc_gz_bridge_360',
                     condition=IfCondition(PythonExpression(["'", LaunchConfiguration('cameras'), "' == '4'"])),
                     parameters=[{'config_file': os.path.join(sim, 'config', 'rover_bridge_360.yaml')},
                                 use_sim_time], output='screen')
    # localization:=ground_truth (default, simulation assumption) | wheel_odom (DiffDrive odometry)
    rover = Node(package='uarc_rover', executable='rover_adapter', prefix=LaunchConfiguration('node_prefix'), output='screen',
                 parameters=[use_sim_time, {'odom_topic': PythonExpression(
                     ["{'ground_truth': '/ground_truth/odom', 'slam': '/slam/odom'}.get('",
                      LaunchConfiguration('localization'), "', '/odom')"])}])
    # localization:=slam -> slam_toolbox (2D lidar) estimates map->odom; map_pose republishes
    # map->base_link as /slam/odom for the adapter. Lidar mount from model.sdf (0.1, 0, 0.12).
    is_slam = IfCondition(PythonExpression(["'", LaunchConfiguration('localization'), "' == 'slam'"]))
    lidar_tf = Node(package='tf2_ros', executable='static_transform_publisher', condition=is_slam,
                    arguments=['--x', '0.1', '--z', '0.12', '--frame-id', 'base_link',
                               '--child-frame-id', 'lidar_link'], parameters=[use_sim_time])
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', prefix=LaunchConfiguration('node_prefix'), name='slam_toolbox',
                output='screen', condition=is_slam,
                parameters=[os.path.join(bring, 'config', 'slam_toolbox.yaml'), use_sim_time])
    target_mapper = Node(package='uarc_perception', executable='target_mapper', prefix=LaunchConfiguration('node_prefix'), parameters=[use_sim_time, {
        'camera_offset': ParameterValue(PythonExpression(["0.18 if '", LaunchConfiguration('cameras'),
                                                         "' == '4' else 0.29"]), value_type=float),
        'min_hits': ParameterValue(PythonExpression(["80 if '", LaunchConfiguration('cameras'), "' == '4' else 20"]), value_type=int),  # 20 per camera
        'image_width': ParameterValue(PythonExpression(["320 if '", LaunchConfiguration('cameras'), "' == '4' else 640"]), value_type=int),
        'hfov': ParameterValue(PythonExpression(["1.5708 if '", LaunchConfiguration('cameras'), "' == '4' else 1.047"]), value_type=float)}])
    lidar_mapper = Node(package='uarc_perception', executable='lidar_mapper', prefix=LaunchConfiguration('node_prefix'), parameters=[use_sim_time])
    map_pose = Node(package='uarc_rover', executable='map_pose', prefix=LaunchConfiguration('node_prefix'), condition=is_slam, parameters=[use_sim_time])
    def perception_node(context):
        # YOLO lives in the UARC venv (~/uarc_ws/.venv); expose its site-packages only to this node
        backend = LaunchConfiguration('backend').perform(context)
        env = {}
        venv_site = os.path.expanduser('~/uarc_ws/.venv/lib/python3.12/site-packages')
        if backend == 'yolo' and os.path.isdir(venv_site):
            env['PYTHONPATH'] = venv_site + os.pathsep + os.environ.get('PYTHONPATH', '')
        common = [os.path.join(bring, 'config', 'perception.yaml'), use_sim_time,
                  {'backend': backend, 'yolo_weights': LaunchConfiguration('yolo_weights').perform(context),
                   'queue_depth': int(LaunchConfiguration('perception_queue').perform(context))}]
        cond = IfCondition(LaunchConfiguration('perception'))
        if LaunchConfiguration('cameras').perform(context) == '4':
            rig = (('front', '/camera/image_raw', 0.0), ('left', '/cam360/left/image_raw', 1.5708),
                   ('back', '/cam360/back/image_raw', 3.1416), ('right', '/cam360/right/image_raw', -1.5708))
            return [Node(package='uarc_perception', executable='perception_node', name=f'uarc_perception_{n}', prefix=LaunchConfiguration('node_prefix'), 
                         output='screen', condition=cond, additional_env=env,
                         parameters=common + [{'image_topic': t, 'hfov': 1.5708, 'bearing_offset': o}])
                    for n, t, o in rig]
        return [Node(package='uarc_perception', executable='perception_node', output='screen', prefix=LaunchConfiguration('node_prefix'), 
                     condition=cond, additional_env=env, parameters=common)]
    perception = OpaqueFunction(function=perception_node)
    mission = Node(package='uarc_core', executable='mission_manager', prefix=LaunchConfiguration('node_prefix'), output='screen',
                   parameters=[os.path.join(bring, 'config', 'rover_mission.yaml'), use_sim_time,
                               {'auto_start': LaunchConfiguration('mission')}])
    mode = Node(package='uarc_core', executable='mode_manager', prefix=LaunchConfiguration('node_prefix'), output='screen',
                parameters=[use_sim_time, {'initial_mode': PythonExpression(
                    ["'AUTONOMOUS' if '", LaunchConfiguration('mission'), "' == 'true' else '", LaunchConfiguration('initial_mode'), "'"])}])
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        # run the robot-computer nodes under a resource profile (scripts/run_embedded.sh), e.g.
        # 'systemd-run --user --scope -q --slice=uarc_pi.slice taskset -c 0-3'; Gazebo is not limited
        DeclareLaunchArgument('node_prefix', default_value=''),
        DeclareLaunchArgument('perception_queue', default_value='5', description='image queue depth (1 = newest frame only)'),
        DeclareLaunchArgument('initial_mode', default_value='HOLD', description='HOLD | MANUAL | AUTONOMOUS (mission:=true forces AUTONOMOUS)'),
        DeclareLaunchArgument('mission', default_value='false', description='auto-start demo mission'),
        DeclareLaunchArgument('perception', default_value='true'),
        DeclareLaunchArgument('cameras', default_value='1', description='1 (front) | 4 (360-degree rig)'),
        DeclareLaunchArgument('backend', default_value='color', description='color | yolo'),
        DeclareLaunchArgument('yolo_weights', default_value=os.path.expanduser('~/uarc_ws/models/yolo11n.pt')),
        DeclareLaunchArgument('localization', default_value='ground_truth',
                              description='ground_truth | wheel_odom | slam'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(sim, 'models')),
        gz, bridge, rover, perception, mission, mode, lidar_tf, slam, map_pose, target_mapper, bridge360, lidar_mapper,
    ])
