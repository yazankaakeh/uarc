"""SLAM pose -> Odometry for the rover adapter (SIMULATION, localization:=slam).

slam_toolbox estimates map->odom from the 2D lidar; the wheel odometry gives odom->base_link.
This node looks up map->base_link with tf2 and republishes it as nav_msgs/Odometry on
/slam/odom (twist copied from wheel odometry), so the rover adapter needs no change: it simply
subscribes to /slam/odom instead of /ground_truth/odom. Until SLAM publishes map->odom the
node publishes nothing (the adapter then reports 'waiting for odometry' and does not move).
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from tf2_ros import Buffer, TransformException, TransformListener


class MapPose(Node):
    def __init__(self):
        super().__init__('uarc_map_pose')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('rate_hz', 20.0)
        self.buf = Buffer(cache_time=Duration(seconds=10))
        self.tfl = TransformListener(self.buf, self)
        self.twist = None
        self.pub = self.create_publisher(Odometry, '/slam/odom', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self._tick)
        self.warned = False
        # slam_toolbox (Jazzy) is a lifecycle node that starts 'unconfigured': bring it up here
        self.declare_parameter('slam_node', '/slam_toolbox')
        sn = self.get_parameter('slam_node').value
        self.get_cli = self.create_client(GetState, f'{sn}/get_state')
        self.chg_cli = self.create_client(ChangeState, f'{sn}/change_state')
        self.slam_state, self.pending = None, False
        self.lc_timer = self.create_timer(1.0, self._lifecycle)

    def _lifecycle(self):
        if self.pending or not self.get_cli.service_is_ready():
            return
        self.pending = True
        self.get_cli.call_async(GetState.Request()).add_done_callback(self._on_state)

    def _on_state(self, fut):
        label = fut.result().current_state.label if fut.result() else ''
        nxt = {'unconfigured': Transition.TRANSITION_CONFIGURE,
               'inactive': Transition.TRANSITION_ACTIVATE}.get(label)
        if label == 'active':
            self.get_logger().info('slam_toolbox active')
            self.lc_timer.cancel()
            return
        if nxt is None:
            self.pending = False
            return
        self.get_logger().info(f'slam_toolbox {label} -> transition {nxt}')
        req = ChangeState.Request()
        req.transition.id = nxt
        self.chg_cli.call_async(req).add_done_callback(lambda f: setattr(self, 'pending', False))

    def _on_odom(self, m):
        self.twist = m.twist

    def _tick(self):
        mf, bf = self.get_parameter('map_frame').value, self.get_parameter('base_frame').value
        try:
            t = self.buf.lookup_transform(mf, bf, Time())
        except TransformException as e:
            if not self.warned:
                self.get_logger().info(f'waiting for {mf}->{bf} ({e.__class__.__name__})')
                self.warned = True
            return
        o = Odometry()
        o.header.stamp = t.header.stamp
        o.header.frame_id = mf
        o.child_frame_id = bf
        o.pose.pose.position.x = t.transform.translation.x
        o.pose.pose.position.y = t.transform.translation.y
        o.pose.pose.position.z = t.transform.translation.z
        o.pose.pose.orientation = t.transform.rotation
        if self.twist is not None:
            o.twist = self.twist
        self.pub.publish(o)


def main():
    rclpy.init()
    n = MapPose()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
