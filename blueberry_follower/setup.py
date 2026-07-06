from glob import glob
from setuptools import find_packages, setup


package_name = "blueberry_follower"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/weights", glob("weights/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="blueberry_follower maintainer",
    maintainer_email="user@example.com",
    description="YOLOv8-based ripe blueberry follower for a ROS2 mobile robot.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "blueberry_follower_node = blueberry_follower.follower_node:main",
        ],
    },
)
