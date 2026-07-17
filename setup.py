from setuptools import setup
from glob import glob

package_name = "multi_lidar_calibration"

setup(
    name=package_name,
    version="2.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="",
    description="Point-cloud registration based multi-LiDAR extrinsic calibration tool for ROS 2",
    license="Apache 2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ndp_multi_lidar_calibrator = multi_lidar_calibration.ndp_multi_lidar_calibrator:main",
            "pointcloud_pair_fuser = multi_lidar_calibration.pointcloud_pair_fuser:main",
        ],
    },
)
