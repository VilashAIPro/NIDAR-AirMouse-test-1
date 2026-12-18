from setuptools import find_packages, setup

package_name = 'nidar_lidar'

setup(
    name=package_name,
    version='0.0.0',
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
    description='Virtual YDLIDAR X2 simulator for NIDAR AirMouse.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'virtual_x2_simulator = nidar_lidar.virtual_x2_simulator:main',
        ],
    },
)
