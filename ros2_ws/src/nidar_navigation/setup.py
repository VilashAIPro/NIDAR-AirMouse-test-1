from glob import glob
from setuptools import find_packages, setup

package_name = 'nidar_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vilash',
    maintainer_email='vilashkumarreddy799@gmail.com',
    description='LiDAR obstacle detection, local costmaps, safe avoidance and adaptive grid navigation.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'obstacle_detector = nidar_navigation.ros_nodes:obstacle_detector_main',
            'local_costmap = nidar_navigation.ros_nodes:local_costmap_main',
            'obstacle_avoidance = nidar_navigation.ros_nodes:avoidance_main',
            'adaptive_navigation = nidar_navigation.ros_nodes:navigation_main',
            'safety_validator = nidar_navigation.ros_nodes:safety_validator_main',
        ],
    },
)
