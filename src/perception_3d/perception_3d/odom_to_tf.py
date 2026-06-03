import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomToTF(Node):
    """Republishes nav_msgs/Odometry as a TF transform.

    Bridges Gazebo ground-truth odometry (/odom, bridged from the
    OdometryPublisher plugin) into the TF tree so RTAB-Map can look up
    odom → base_link without needing ICP odometry.
    """

    def __init__(self):
        super().__init__('odom_to_tf')
        self._br = TransformBroadcaster(self)
        self.create_subscription(Odometry, 'odom', self._cb, 10)

    def _cb(self, msg: Odometry) -> None:
        t = TransformStamped()
        t.header = msg.header
        t.child_frame_id = msg.child_frame_id or 'base_link'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self._br.sendTransform(t)


def main():
    rclpy.init()
    rclpy.spin(OdomToTF())
    rclpy.shutdown()
