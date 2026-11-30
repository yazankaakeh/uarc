"""Ground-truth odometry for a Gazebo model (SIMULATION, used for the drone).

The rover world publishes /ground_truth/odom itself (OdometryPublisher plugin); PX4's x500 models do
not. This node reads Gazebo's /world/<w>/dynamic_pose/info (bridged to tf2_msgs/TFMessage on
/gz/dynamic_poses) and republishes the pose of `model` as nav_msgs/Odometry on /ground_truth/odom,
so localization_error and the value-mission scorer work unchanged for the drone.

ros2 run uarc_benchmarks gz_truth --ros-args -p model:=x500_mono_cam_down_0
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class GzTruth(Node):
    def __init__(self):
        super().__init__('uarc_gz_truth')
        self.declare_parameter('model', 'x500_mono_cam_down_0')
        self.declare_parameter('topic', '/gz/dynamic_poses')
        self.pub = self.create_publisher(Odometry, '/ground_truth/odom', 10)
        self.create_subscription(TFMessage, self.get_parameter('topic').value, self._on_poses, 10)

    def _on_poses(self, m):
        # ros_gz_bridge drops the entity names in Pose_V -> TFMessage (child_frame_id is empty), so
        # fall back to the order: the only dynamic model in the arena is the drone and Gazebo lists a
        # model before its links, so entry 0 is the drone body (checked against `gz topic -e`)
        name = self.get_parameter('model').value
        for i, t in enumerate(m.transforms):
            if t.child_frame_id == name or (not t.child_frame_id and i == 0):
                o = Odometry()
                o.header.stamp = self.get_clock().now().to_msg()
                o.header.frame_id = 'world'
                o.child_frame_id = name
                tr = t.transform.translation
                o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = tr.x, tr.y, tr.z
                o.pose.pose.orientation = t.transform.rotation
                self.pub.publish(o)
                return


def main():
    rclpy.init()
    n = GzTruth()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
