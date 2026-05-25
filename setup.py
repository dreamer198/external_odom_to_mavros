from glob import glob
from setuptools import find_packages, setup

package_name = "external_odom_to_mavros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dreamer198",
    maintainer_email="dreamer198@example.com",
    description=(
        "Bridge external ROS 2 odometry or pose estimates to MAVROS vision pose "
        "input for PX4 external vision fusion."
    ),
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "bridge_node = external_odom_to_mavros.bridge_node:main",
            "odom_transformer = external_odom_to_mavros.odom_transformer:main",
        ],
    },
)
