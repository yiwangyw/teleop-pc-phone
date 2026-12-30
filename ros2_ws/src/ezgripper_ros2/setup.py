from glob import glob

from setuptools import find_packages, setup


PACKAGE_NAME = "ezgripper_ros2"


setup(
    name=PACKAGE_NAME,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{PACKAGE_NAME}"],
        ),
        (f"share/{PACKAGE_NAME}", ["package.xml"]),
        (f"share/{PACKAGE_NAME}/config", glob("config/*.yaml")),
        (f"share/{PACKAGE_NAME}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "pyserial>=3.5,<4"],
    zip_safe=False,
    maintainer="teleop-fps maintainers",
    maintainer_email="maintainers@example.com",
    description="ROS 2 Jazzy hardware interface for SAKE Robotics EZGripper.",
    license="Apache-2.0",
    # Colcon's Python test task uses this legacy metadata to select pytest.
    entry_points={
        "console_scripts": [
            "ezgripper_node = ezgripper_ros2.node:main",
        ],
    },
)
