from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'inspection_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mercwrite',
    maintainer_email='markandrew1805@gmail.com',
    description='Autonomous orbital inspection mission for PX4 drone',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_executor = inspection_mission.mission_executor:main',
        ],
    },
)
