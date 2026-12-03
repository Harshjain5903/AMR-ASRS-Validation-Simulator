import os
from glob import glob

from setuptools import find_packages, setup

package_name = "warehouse_scenarios"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "scenarios"), glob("scenarios/*.json")),
        (os.path.join("share", package_name, "schema"),
         glob(os.path.join(package_name, "schema", "*.json"))),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Maintainer",
    maintainer_email="maintainer@example.com",
    description="Scenario schema, validation, schedule and seeded generators.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": []},
)
