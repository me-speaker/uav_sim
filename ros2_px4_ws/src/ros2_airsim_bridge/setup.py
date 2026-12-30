from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ros2_airsim_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
    ],
    install_requires=[
        'setuptools',
        'airsim',          
        'rclpy',
        'geometry_msgs',
        'std_msgs',
    ],
    zip_safe=True,
    maintainer='speaker',
    maintainer_email='525705262@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'single_perception = ros2_airsim_bridge.perception.perception_from_airsim:main',
            'single_executor = ros2_airsim_bridge.execution.execution_in_airsim:main',
            'single_decision = ros2_airsim_bridge.decision.decision:main',
            'base_perception = ros2_airsim_bridge.perception_node:main',
            'get_dataset = ros2_airsim_bridge.dataset.get_dataset:main',
            'direct_control = ros2_airsim_bridge.bin.control_noslave_node:main',
            'test_node = ros2_airsim_bridge.bin.test_node:main',
            'map_local = ros2_airsim_bridge.perception.map_loc:main',
            'px4_control = ros2_airsim_bridge.px4_control.waypoint_follower:main',
        ],
    },
)
