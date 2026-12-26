from glob import glob
import os

from setuptools import find_packages, setup

package_name = "smart_anti_ice_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="q133ss",
    maintainer_email="q133ss@users.noreply.github.com",
    description="ROS 2 bridge for the Smart Anti-Ice telemetry hub",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "telemetry_bridge = smart_anti_ice_bridge.bridge:main",
        ],
    },
)
