"""Drone UARC stack. PX4 SITL + Gazebo + MicroXRCEAgent are started separately by
scripts/run_drone_sim.sh (PX4 owns its Gazebo instance and low-level control).

ros2 launch uarc_bringup drone_sim.launch.py [mission:=true] [perception:=false]
    [cam_model:=x500_mono_cam | x500_mono_cam_down] [backend:=color|yolo] [yolo_weights:=...]
cam_model:=x500_mono_cam_down also starts the shared target mapper in ground-projection mode
(downward camera + altitude instead of camera + lidar), for the value mission.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bring = get_package_share_directory('uarc_bringup')
    drone = Node(package='uarc_drone', executable='drone_adapter', output='screen')
    mission = Node(package='uarc_core', executable='mission_manager', output='screen',
                   parameters=[os.path.join(bring, 'config', 'drone_mission.yaml'),
                               {'auto_start': LaunchConfiguration('mission')}])

    def camera_nodes(context):
        if LaunchConfiguration('perception').perform(context) != 'true':
            return []
        model = LaunchConfiguration('cam_model').perform(context)
        backend = LaunchConfiguration('backend').perform(context)
        topic = LaunchConfiguration('image_topic').perform(context)
        env = {}
        venv_site = os.path.expanduser('~/uarc_ws/.venv/lib/python3.12/site-packages')
        if backend == 'yolo' and os.path.isdir(venv_site):     # YOLO lives in the UARC venv
            env['PYTHONPATH'] = venv_site + os.pathsep + os.environ.get('PYTHONPATH', '')
        gz_img = f'/world/default/model/{model}_0/link/camera_link/sensor/imager/image'
        nodes = [
            Node(package='uarc_perception', executable='perception_node', output='screen', additional_env=env,
                 parameters=[os.path.join(bring, 'config', 'perception.yaml'),
                             {'image_topic': topic, 'hfov': 1.74, 'backend': backend,
                              'yolo_weights': LaunchConfiguration('yolo_weights').perform(context),
                              'yolo_imgsz': 640 if backend == 'yolo' else 320}]),
            # PX4 camera (Gazebo) -> ROS 2; /clock for sim-time latency measurement
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='uarc_drone_cam_bridge', output='screen',
                 arguments=[gz_img + '@sensor_msgs/msg/Image[gz.msgs.Image', '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                 remappings=[(gz_img, topic)]),
        ]
        if model.endswith('_down'):
            # same shared target mapper as the rover, ground-projection mode (640x480 after resize)
            nodes.append(Node(package='uarc_perception', executable='target_mapper', output='screen',
                              parameters=[{'mode': 'ground', 'hfov': 1.74, 'image_width': 640, 'image_height': 480,
                                           'min_hits': 15, 'min_views': 2, 'range_ratio_max': 2.0}]))
            # SIMULATION ground truth for the benchmarks (/ground_truth/odom, like the rover world)
            nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='uarc_drone_truth_bridge',
                              arguments=['/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
                              remappings=[('/world/default/dynamic_pose/info', '/gz/dynamic_poses')]))
            nodes.append(Node(package='uarc_benchmarks', executable='gz_truth', parameters=[{'model': f'{model}_0'}]))
        return nodes

    mode = Node(package='uarc_core', executable='mode_manager', output='screen',
                parameters=[{'initial_mode': PythonExpression(
                    ["'AUTONOMOUS' if '", LaunchConfiguration('mission'), "' == 'true' else '", LaunchConfiguration('initial_mode'), "'"])}])
    return LaunchDescription([
        DeclareLaunchArgument('initial_mode', default_value='HOLD', description='HOLD | MANUAL | AUTONOMOUS (mission:=true forces AUTONOMOUS)'),
        DeclareLaunchArgument('mission', default_value='false'),
        DeclareLaunchArgument('perception', default_value='false'),
        DeclareLaunchArgument('cam_model', default_value='x500_mono_cam'),
        DeclareLaunchArgument('backend', default_value='color', description='color | yolo'),
        DeclareLaunchArgument('yolo_weights', default_value=os.path.expanduser('~/uarc_ws/models/yolo11n.pt')),
        DeclareLaunchArgument('image_topic', default_value='/drone/camera/image_raw'),
        drone, mission, mode, OpaqueFunction(function=camera_nodes),
    ])
