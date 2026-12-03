import os
from glob import glob

from setuptools import find_packages, setup

package_name = "warehouse_orchestrator"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={package_name: ["viewer_template.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Maintainer",
    maintainer_email="maintainer@example.com",
    description="Task, traffic, station and recovery orchestration with headless and ROS 2 backends.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ['orchestrator_node = warehouse_orchestrator.ros_node:main', 'warehouse_sim = warehouse_orchestrator.cli:main']},
)
