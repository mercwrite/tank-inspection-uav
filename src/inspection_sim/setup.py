from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'inspection_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'models', 'x500_inspection'),
         glob('models/x500_inspection/*')),
        (os.path.join('share', package_name, 'models', 'x500_depth_rgbd'),
         glob('models/x500_depth_rgbd/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mercwrite',
    maintainer_email='markandrew1805@gmail.com',
    description='Gazebo world and drone model for tank inspection',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
