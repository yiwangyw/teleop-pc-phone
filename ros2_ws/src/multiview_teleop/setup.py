from glob import glob
from pathlib import Path

from setuptools import find_packages, setup


PACKAGE_NAME = "multiview_teleop"


def data_files() -> list[tuple[str, list[str]]]:
    entries: list[tuple[str, list[str]]] = [
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE_NAME}"]),
        (f"share/{PACKAGE_NAME}", ["package.xml"]),
        (f"share/{PACKAGE_NAME}/launch", glob("launch/*.launch.py")),
    ]
    for filename in glob("config/**/*.yaml", recursive=True):
        parent = Path(filename).parent
        entries.append((f"share/{PACKAGE_NAME}/{parent}", [filename]))
    return entries


setup(
    name=PACKAGE_NAME,
    version="1.0.0",
    packages=find_packages(exclude=("tests",)),
    data_files=data_files(),
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="teleop-fps maintainers",
    maintainer_email="maintainers@example.com",
    description="Production multi-camera Cartesian teleoperation GUI for ROS 2 robots.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "multiview_teleop = multiview_teleop.app:main",
        ],
    },
)
