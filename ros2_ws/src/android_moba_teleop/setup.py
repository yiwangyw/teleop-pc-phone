from glob import glob
from pathlib import Path

from setuptools import find_packages, setup


PACKAGE_NAME = "android_moba_teleop"


def data_files() -> list[tuple[str, list[str]]]:
    entries = [
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE_NAME}"]),
        (f"share/{PACKAGE_NAME}", ["package.xml", "README.md"]),
        (f"share/{PACKAGE_NAME}/launch", glob("launch/*.launch.py")),
    ]
    for filename in glob("config/**/*.yaml", recursive=True):
        entries.append((f"share/{PACKAGE_NAME}/{Path(filename).parent}", [filename]))
    return entries


setup(
    name=PACKAGE_NAME,
    version="2.0.0",
    packages=find_packages(exclude=("test", "tests")),
    data_files=data_files(),
    install_requires=["setuptools", "websockets>=15,<16"],
    zip_safe=False,
    maintainer="teleop-fps maintainers",
    maintainer_email="maintainers@example.com",
    description="Secure native Android controls for the real UR3e Cartesian teleop stack.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "android_moba_teleop = android_moba_teleop.app:main",
            "phone_apriltag_tracker = android_moba_teleop.phone_apriltag_tracker:main",
        ],
    },
)
