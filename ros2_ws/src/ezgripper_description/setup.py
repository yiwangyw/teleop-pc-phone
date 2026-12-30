from glob import glob

from setuptools import find_packages, setup


PACKAGE_NAME = "ezgripper_description"


setup(
    name=PACKAGE_NAME,
    version="1.0.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{PACKAGE_NAME}"],
        ),
        (f"share/{PACKAGE_NAME}", ["package.xml"]),
        (
            f"share/{PACKAGE_NAME}/config",
            glob("config/ezgripper_tcp_v1.yaml") or ["config/template/ezgripper_tcp_v1.yaml"],
        ),
        (f"share/{PACKAGE_NAME}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE_NAME}/srdf", glob("srdf/*")),
        (f"share/{PACKAGE_NAME}/urdf", glob("urdf/*")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=False,
    maintainer="teleop-fps maintainers",
    maintainer_email="maintainers@example.com",
    description="Canonical EZGripper TCP description and runtime safety guard.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "capture_tcp_frame = ezgripper_description.capture_tcp_frame:main",
            "tcp_frame_guard = ezgripper_description.tcp_frame_guard:main",
            "wait_for_valid_tcp = ezgripper_description.wait_for_valid_tcp:main",
        ],
    },
)
