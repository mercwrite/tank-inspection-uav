import json
import os
import numpy as np
from datetime import datetime
from typing import List, Optional
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from std_msgs.msg import String
import rclpy
from rclpy.node import Node


def write_report(defects: List[dict], output_dir: str = '/tmp/inspection_reports') -> str:
    os.makedirs(output_dir, exist_ok=True)
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(output_dir, f'report_{timestamp}.json')
    report = {
        'timestamp': timestamp,
        'total_defects': len(defects),
        'defects': defects,
    }
    with open(path, 'w') as f:
        json.dump(report, f, indent=2)
    return path


def save_pcd(points: np.ndarray, output_dir: str = '/tmp/inspection_reports') -> str:
    import open3d as o3d
    os.makedirs(output_dir, exist_ok=True)
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(output_dir, f'map_{timestamp}.pcd')
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points.astype(np.float64))
    o3d.io.write_point_cloud(path, pcd)
    return path


class ReportWriter(Node):
    def __init__(self):
        super().__init__('report_writer')
        self.declare_parameter('output_dir', '/tmp/inspection_reports')
        self._defects: List[dict] = []
        self._cloud_points: Optional[np.ndarray] = None

        self.create_subscription(String, '/defects/registry', self._on_registry, 10)
        self.create_subscription(PointCloud2, '/rtabmap/cloud_map', self._on_cloud, 1)

    def _on_registry(self, msg: String):
        try:
            self._defects = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f'Malformed registry message: {e}')

    def _on_cloud(self, msg: PointCloud2):
        pts = np.array(
            [[p[0], p[1], p[2]] for p in
             pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)],
            dtype=np.float32,
        )
        if len(pts):
            self._cloud_points = pts

    def destroy_node(self):
        try:
            output_dir = self.get_parameter('output_dir').value
            path = write_report(self._defects, output_dir)
            self.get_logger().info(f'Report saved: {path} ({len(self._defects)} defects)')
            if self._cloud_points is not None:
                pcd_path = save_pcd(self._cloud_points, output_dir)
                self.get_logger().info(f'Map saved: {pcd_path}')
        except Exception as e:
            self.get_logger().error(f'Failed to save report: {e}')
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ReportWriter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
