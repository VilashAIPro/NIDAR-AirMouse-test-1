from glob import glob
from setuptools import find_packages, setup

package_name = "nidar_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="vilash",
    maintainer_email="vilashkumarreddy799@gmail.com",
    description="NIDAR mission state orchestration and frontier-goal planning (no actuator control).",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "mission_manager = nidar_mission.mission_manager:main",
        ],
    },
)
