import json
import os
import tempfile
import pytest
from inspection_viz.report_writer import write_report


def test_writes_json_file():
    defects = [
        {'defect_type': 'corrosion', 'x': 1.0, 'y': 2.0, 'z': 3.0, 'source': 'visual'},
    ]
    with tempfile.TemporaryDirectory() as tmpdir:
        path = write_report(defects, output_dir=tmpdir)
        assert os.path.exists(path)
        assert path.endswith('.json')


def test_report_contains_defect_list():
    defects = [
        {'defect_type': 'rust', 'x': 0.5, 'y': 1.5, 'z': 4.0, 'source': 'visual'},
        {'defect_type': 'geometric_deformation', 'x': 2.0, 'y': 0.0, 'z': 3.5, 'source': 'geometric'},
    ]
    with tempfile.TemporaryDirectory() as tmpdir:
        path = write_report(defects, output_dir=tmpdir)
        with open(path) as f:
            report = json.load(f)
        assert report['total_defects'] == 2
        assert len(report['defects']) == 2
        assert report['defects'][0]['defect_type'] == 'rust'


def test_report_has_timestamp():
    with tempfile.TemporaryDirectory() as tmpdir:
        path = write_report([], output_dir=tmpdir)
        with open(path) as f:
            report = json.load(f)
        assert 'timestamp' in report
        assert report['total_defects'] == 0
        assert report['defects'] == []


def test_creates_output_dir_if_missing():
    with tempfile.TemporaryDirectory() as tmpdir:
        nested = os.path.join(tmpdir, 'a', 'b', 'c')
        path = write_report([], output_dir=nested)
        assert os.path.exists(path)


def test_save_pcd_writes_file():
    import numpy as np
    import open3d as o3d
    from inspection_viz.report_writer import save_pcd
    points = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    with tempfile.TemporaryDirectory() as tmpdir:
        path = save_pcd(points, output_dir=tmpdir)
        assert os.path.exists(path)
        assert path.endswith('.pcd')
        pcd = o3d.io.read_point_cloud(path)
        assert len(pcd.points) == 2


def test_on_registry_ignores_malformed_json():
    from unittest.mock import MagicMock
    from std_msgs.msg import String
    from inspection_viz.report_writer import ReportWriter
    import rclpy
    rclpy.init(args=[])
    try:
        node = ReportWriter()
        msg = String()
        msg.data = 'not valid json {'
        node._on_registry(msg)
        assert node._defects == []
    finally:
        node.destroy_node()
        rclpy.shutdown()