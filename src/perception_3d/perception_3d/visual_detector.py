import os
import numpy as np
import torch
import cv2
import PIL.Image
from typing import Optional, Tuple
import open_clip
import tf2_ros
import tf2_geometry_msgs
from cv_bridge import CvBridge
import message_filters
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import MarkerArray, Marker
import rclpy
import rclpy.time
from rclpy.node import Node


def build_camera_matrix(fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    return np.array([
        [fx,  0, cx],
        [ 0, fy, cy],
        [ 0,  0,  1],
    ], dtype=np.float64)


def mask_to_3d_point(
    mask: np.ndarray,
    depth: np.ndarray,
    K: np.ndarray,
) -> Optional[Tuple[float, float, float]]:
    rows, cols = np.where(mask)
    if len(rows) == 0:
        return None

    center_row = int(np.mean(rows))
    center_col = int(np.mean(cols))

    z = float(depth[center_row, center_col])
    if z <= 0 or not np.isfinite(z):
        return None

    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    x = (center_col - cx) * z / fx
    y = (center_row - cy) * z / fy
    return (x, y, z)


class VisualDefectDetector(Node):
    DEFECT_LABELS = ["corrosion", "rust", "crack", "discoloration", "clean surface"]
    CLEAN_LABEL = "clean surface"
    CLIP_THRESHOLD = 0.6
    PROCESS_EVERY_N_FRAMES = 10

    def __init__(self):
        super().__init__('visual_defect_detector')

        device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.get_logger().info(f'Visual detector using: {device}')

        from sam2.build_sam import build_sam2
        from sam2.automatic_mask_generator import SAM2AutomaticMaskGenerator
        sam2_model = build_sam2('configs/sam2.1/sam2.1_hiera_s.yaml',
                        os.path.expanduser('~/.cache/sam2/sam2.1_hiera_small.pt'),
                        device=device)
        self._mask_generator = SAM2AutomaticMaskGenerator(
            model=sam2_model,
            points_per_side=16,
            pred_iou_thresh=0.86,
            stability_score_thresh=0.92,
            min_mask_region_area=500,
        )

        self._clip_model, _, self._clip_preprocess = open_clip.create_model_and_transforms(
            'ViT-B-32', pretrained='openai', device=device
        )
        self._clip_tokenizer = open_clip.get_tokenizer('ViT-B-32')
        self._device = device

        tokens = self._clip_tokenizer(self.DEFECT_LABELS).to(device)
        with torch.no_grad():
            self._text_features = self._clip_model.encode_text(tokens)
            self._text_features /= self._text_features.norm(dim=-1, keepdim=True)

        self._bridge = CvBridge()
        self._K: Optional[np.ndarray] = None
        self._frame_count = 0
        self._marker_id = 0
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        rgb_sub = message_filters.Subscriber(self, Image, '/camera/image')
        depth_sub = message_filters.Subscriber(self, Image, '/camera/depth_image')
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=10, slop=0.1
        )
        self._sync.registerCallback(self._on_images)

        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 self._on_camera_info, 10)
        self._marker_pub = self.create_publisher(MarkerArray, '/defects/visual', 10)

    def _on_camera_info(self, msg: CameraInfo):
        if self._K is None:
            k = msg.k
            self._K = build_camera_matrix(k[0], k[4], k[2], k[5])

    def _on_images(self, rgb_msg: Image, depth_msg: Image):
        self._frame_count += 1
        if self._frame_count % self.PROCESS_EVERY_N_FRAMES != 0:
            return
        if self._K is None:
            return

        try:
            tf = self._tf_buffer.lookup_transform(
                'map',
                rgb_msg.header.frame_id,
                rclpy.time.Time(),
            )
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'TF lookup failed: {e}', throttle_duration_sec=5.0)
            return

        rgb = self._bridge.imgmsg_to_cv2(rgb_msg, 'rgb8')
        depth = self._bridge.imgmsg_to_cv2(depth_msg, '32FC1')

        masks = self._mask_generator.generate(rgb)
        marker_array = MarkerArray()

        for mask_data in masks:
            mask = mask_data['segmentation']
            label, similarity = self._classify_mask(rgb, mask)

            if label == self.CLEAN_LABEL or similarity < self.CLIP_THRESHOLD:
                continue

            cam_point = mask_to_3d_point(mask, depth, self._K)
            if cam_point is None:
                continue

            ps = PointStamped()
            ps.header = rgb_msg.header
            ps.point.x, ps.point.y, ps.point.z = cam_point
            map_ps = tf2_geometry_msgs.do_transform_point(ps, tf)
            map_point = (map_ps.point.x, map_ps.point.y, map_ps.point.z)

            marker_array.markers.append(
                self._make_marker(map_point, label, rgb_msg.header.stamp)
            )

        if marker_array.markers:
            self._marker_pub.publish(marker_array)

    def _classify_mask(self, rgb: np.ndarray, mask: np.ndarray) -> Tuple[str, float]:
        rows, cols = np.where(mask)
        if len(rows) == 0:
            return self.CLEAN_LABEL, 0.0

        cropped = rgb[rows.min():rows.max() + 1, cols.min():cols.max() + 1]
        pil_img = self._clip_preprocess(
            PIL.Image.fromarray(cropped)
        ).unsqueeze(0).to(self._device)

        with torch.no_grad():
            img_feat = self._clip_model.encode_image(pil_img)
            img_feat /= img_feat.norm(dim=-1, keepdim=True)
            sims = (img_feat @ self._text_features.T).squeeze(0)

        best = sims.argmax().item()
        return self.DEFECT_LABELS[best], float(sims[best])

    def _make_marker(self, point, label, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = stamp
        m.ns = 'visual_defects'
        m.id = self._marker_id
        self._marker_id += 1
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = point
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.25
        m.color.a = 1.0
        m.color.r = 1.0
        m.text = label
        return m


def main(args=None):
    rclpy.init(args=args)
    node = VisualDefectDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()