from glob import glob

from setuptools import find_packages, setup


PACKAGE_NAME = "teleop_fps_external_calibration"


setup(
    name=PACKAGE_NAME,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{PACKAGE_NAME}"],
        ),
        (f"share/{PACKAGE_NAME}", ["package.xml", "README.md", "LICENSE"]),
        (f"share/{PACKAGE_NAME}/config", glob("config/*")),
        (f"share/{PACKAGE_NAME}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="teleop-fps maintainers",
    maintainer_email="maintainers@example.com",
    description="External-camera eye-on-base calibration for a UR3e.",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "apriltag_tf_tracker = "
            "teleop_fps_external_calibration.apriltag_tf_tracker:main",
            "confirmed_moveit_sampler = "
            "teleop_fps_external_calibration.confirmed_moveit_sampler:main",
        ]
    },
)
