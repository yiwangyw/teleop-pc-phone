from setuptools import find_packages, setup


setup(
    name="teleop_recording",
    version="0.1.0",
    packages=find_packages(exclude=("tests",)),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/teleop_recording"]),
        ("share/teleop_recording", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="teleop-fps maintainers",
    maintainer_email="maintainers@example.com",
    description="Shared CSV session recording for all teleoperation front ends.",
    license="Apache-2.0",
)
