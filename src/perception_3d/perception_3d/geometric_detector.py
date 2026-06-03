import numpy as np
import open3d as o3d
from typing import List
import sensor_msgs_py.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray, Marker
import rclpy
from rclpy.node import Node


def compute_normal_deviations(
    points: np.ndarray,
    search_radius: float = 0.15,
    max_nn: int = 30,
) -> np.ndarray:
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.estimate_normals(
        search_param=o3d.geometry.KDTreeSearchParamHybrid(
            radius=search_radius, max_nn=max_nn
        )
    )
    normals = np.asarray(pcd.normals)
    if len(normals) == 0:
        return np.zeros(len(points))

    kdtree = o3d.geometry.KDTreeFlann(pcd)
    deviations = np.zeros(len(points))

    for i in range(len(points)):
        _, idx, _ = kdtree.search_radius_vector_3d(pcd.points[i], search_radius)
        if len(idx) < 3:
            continue
        neighbor_normals = normals[np.array(idx)]
        mean_normal = neighbor_normals.mean(axis=0)
        norm = np.linalg.norm(mean_normal)
        if norm < 1e-8:
            continue
        mean_normal /= norm
        dots = np.clip(neighbor_normals @ mean_normal, -1.0, 1.0)
        deviations[i] = float(np.degrees(np.arccos(np.abs(dots)).mean()))

    return deviations


def cluster_anomaly_points(
    points: np.ndarray,
    eps: float = 0.2,
    min_points: int = 10,
) -> List[np.ndarray]:
    if len(points) < min_points:
        return []

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    labels = np.array(pcd.cluster_dbscan(eps=eps, min_points=min_points))

    centroids = []
    for label in set(labels):
        if label < 0:
            continue
        cluster = points[labels == label]
        centroids.append(cluster.mean(axis=0))
    return centroids


class GeometricDefectDetector(Node):
    DEVIATION_THRESHOLD = 25.0  # degrees
    MIN_CLUSTER_POINTS = 20

    def __init__(self):
        super().__init__('geometric_defect_detector')
        self._marker_id = 0

        self.create_subscription(PointCloud2, '/rtabmap/cloud_map',
                                 self._on_cloud, 1)
        self._marker_pub = self.create_publisher(MarkerArray, '/defects/geometric', 10)

    def _on_cloud(self, msg: PointCloud2):
        pts = np.array([
            [p[0], p[1], p[2]]
            for p in pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        ])
        if len(pts) < 50:
            return

        deviations = compute_normal_deviations(pts)
        anomaly_pts = pts[deviations > self.DEVIATION_THRESHOLD]
        centroids = cluster_anomaly_points(anomaly_pts, min_points=self.MIN_CLUSTER_POINTS)

        if not centroids:
            return

        marker_array = MarkerArray()
        for centroid in centroids:
            marker_array.markers.append(self._make_marker(centroid, msg.header))
        self._marker_pub.publish(marker_array)

    def _make_marker(self, centroid: np.ndarray, header) -> Marker:
        m = Marker()
        m.header = header
        m.ns = 'geometric_defects'
        m.id = self._marker_id
        self._marker_id += 1
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = float(centroid[0])
        m.pose.position.y = float(centroid[1])
        m.pose.position.z = float(centroid[2])
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.35
        m.color.a = 1.0
        m.color.r = 1.0
        m.color.g = 1.0  # yellow
        return m


def main(args=None):
    rclpy.init(args=args)
    node = GeometricDefectDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()