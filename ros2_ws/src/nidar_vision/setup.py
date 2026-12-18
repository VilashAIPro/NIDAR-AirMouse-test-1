import os
from setuptools import find_packages, setup

package_name = 'nidar_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'models'), ['yolo11n.pt']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vilash',
    maintainer_email='vilashkumarreddy799@gmail.com',
    description='NIDAR AirMouse Vision Module',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'phone_camera = nidar_vision.phone_camera_node:main',
            'person_detection = nidar_vision.person_detection_node:main',
        ],
    },
)
