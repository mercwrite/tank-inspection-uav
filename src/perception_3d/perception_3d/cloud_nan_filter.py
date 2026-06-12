import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2


class CloudNanFilter(Node):
    """Strips NaN/Inf points from a PointCloud2 before ICP odometry.

    icp_odometry resets scan_cloud_max_points to full cloud size for non-dense
    clouds, bypassing the voxel filter and letting NaN reach the kdtree assert.
    Publishing a pre-filtered dense cloud avoids this RTAB-Map 0.22 limitation.
    """

    def __init__(self):
        super().__init__('cloud_nan_filter')
        self.pub = self.create_publisher(PointCloud2, 'output', 10)
        self.sub = self.create_subscription(PointCloud2, 'input', self._cb, 10)

    def _cb(self, msg: PointCloud2) -> None:
        pts = pc2.read_points_numpy(msg, field_names=['x', 'y', 'z'], skip_nans=True)
        if pts.shape[0] == 0:
            return
        out = pc2.create_cloud_xyz32(msg.header, pts)
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(CloudNanFilter())
    rclpy.shutdown()
