import json
import math
from dataclasses import dataclass, asdict
from typing import List, Tuple
from visualization_msgs.msg import MarkerArray, Marker
from std_msgs.msg import String
import rclpy
from rclpy.node import Node


@dataclass
class DefectRecord:
    defect_type: str
    x: float
    y: float
    z: float
    source: str


class DefectRegistry:
    def __init__(self, dedup_radius: float = 0.5):
        self._records: List[DefectRecord] = []
        self._dedup_radius = dedup_radius

    def add(self, defect_type: str, position: Tuple[float, float, float], source: str):
        x, y, z = position
        for existing in self._records:
            dist = math.sqrt(
                (existing.x - x) ** 2 +
                (existing.y - y) ** 2 +
                (existing.z - z) ** 2
            )
            if dist < self._dedup_radius:
                return
        self._records.append(DefectRecord(defect_type=defect_type, x=x, y=y, z=z, source=source))

    def __len__(self):
        return len(self._records)

    def to_dict_list(self) -> List[dict]:
        return [asdict(r) for r in self._records]


class DefectAggregator(Node):
    def __init__(self):
        super().__init__('defect_aggregator')
        self._registry = DefectRegistry(dedup_radius=0.5)

        self.create_subscription(MarkerArray, '/defects/visual', self._on_visual, 10)
        self.create_subscription(MarkerArray, '/defects/geometric', self._on_geometric, 10)

        self._all_pub = self.create_publisher(MarkerArray, '/defects/all', 10)
        self._registry_pub = self.create_publisher(String, '/defects/registry', 10)

    def _on_visual(self, msg: MarkerArray):
        for marker in msg.markers:
            p = marker.pose.position
            self._registry.add(marker.text or 'unknown', (p.x, p.y, p.z), 'visual')
            self.get_logger().info(f'Visual defect: {marker.text} ({len(self._registry)} total)')
        self._publish()

    def _on_geometric(self, msg: MarkerArray):
        for marker in msg.markers:
            p = marker.pose.position
            self._registry.add('geometric_deformation', (p.x, p.y, p.z), 'geometric')
            self.get_logger().info(f'Geometric defect at ({p.x:.2f}, {p.y:.2f}, {p.z:.2f})')
        self._publish()

    def _publish(self):
        registry_msg = String()
        registry_msg.data = json.dumps(self._registry.to_dict_list())
        self._registry_pub.publish(registry_msg)

        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, rec in enumerate(self._registry.to_dict_list()):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns = 'all_defects'
            m.id = i
            m.action = Marker.ADD
            m.pose.position.x = rec['x']
            m.pose.position.y = rec['y']
            m.pose.position.z = rec['z']
            m.pose.orientation.w = 1.0
            m.color.a = 1.0
            if rec['source'] == 'visual':
                m.type = Marker.SPHERE
                m.scale.x = m.scale.y = m.scale.z = 0.25
                m.color.r = 1.0
            else:
                m.type = Marker.CUBE
                m.scale.x = m.scale.y = m.scale.z = 0.35
                m.color.r = 1.0
                m.color.g = 1.0
            m.text = rec['defect_type']
            marker_array.markers.append(m)
        self._all_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = DefectAggregator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()