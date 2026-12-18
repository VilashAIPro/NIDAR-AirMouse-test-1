from setuptools import find_packages, setup

package_name = 'nidar_gcs_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vilash',
    maintainer_email='vilashkumarreddy799@gmail.com',
    description='ROS 2 telemetry bridge for the NIDAR Ground Control Station',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'bridge = nidar_gcs_bridge.bridge_node:main',
        ],
    },
)
