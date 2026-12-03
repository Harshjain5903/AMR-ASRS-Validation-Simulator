import os
from glob import glob

from setuptools import find_packages, setup

package_name = "warehouse_analysis"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Maintainer",
    maintainer_email="maintainer@example.com",
    description="Event-log checks, cycle-time metrics and paired comparison.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": []},
)
