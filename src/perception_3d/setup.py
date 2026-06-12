from setuptools import setup
import os
from glob import glob

package_name = 'perception_3d'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'cloud_nan_filter = perception_3d.cloud_nan_filter:main',
            'odom_to_tf = perception_3d.odom_to_tf:main',
            'visual_defect_detector = perception_3d.visual_detector:main',
            'geometric_defect_detector = perception_3d.geometric_detector:main',
            'defect_aggregator = perception_3d.defect_aggregator:main',
        ],
    },
)