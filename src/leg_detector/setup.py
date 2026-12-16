import os
from glob import glob

from setuptools import find_packages, setup

package_name = "leg_detector"

data_files = [
    ("share/ament_index/resource_index/packages", ["resource/leg_detector"]),
    (os.path.join("share", package_name), ["package.xml"]),
]

for directory in ("config", "description", "launch", "rosbag", "worlds"):
    for path in glob(os.path.join(directory, "**", "*"), recursive=True):
        if (
            os.path.isfile(path)
            and "__pycache__" not in path
            and not path.endswith(".pyc")
        ):
            destination = os.path.join("share", package_name, os.path.dirname(path))
            data_files.append((destination, [path]))

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ankur",
    maintainer_email="abodhe@andrew.cmu.edu",
    description="LiDAR-based leg detection and people tracking for ROS 2",
    license="TODO: License declaration",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "detect_leg_clusters = leg_detector.detect_leg_clusters:main",
            "joint_leg_tracker = leg_detector.joint_leg_tracker:main",
            "local_occupancy_grid_mapping = "
            "leg_detector.local_occupancy_grid_mapping:main",
            "inflated_human_scan = leg_detector.inflated_human_scan:main",
            "publish_initial_pose = leg_detector.publish_initial_pose:main",
        ],
    },
)
