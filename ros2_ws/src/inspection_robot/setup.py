import os
from glob import glob

from setuptools import setup

package_name = "inspection_robot"


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    entry_points={
        "console_scripts": [
            "joint_state_zero_publisher = inspection_robot.joint_state_zero_publisher:main",
        ],
    },
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*")),
        (
            os.path.join("share", package_name, "models", "inspection_robot"),
            glob("models/inspection_robot/*"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Michael",
    maintainer_email="you@example.com",
    description="URDF, simulation, and bringup for the autonomous inspection robot.",
    license="MIT",
)
