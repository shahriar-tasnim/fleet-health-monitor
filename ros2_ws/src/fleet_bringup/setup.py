from glob import glob

from setuptools import setup

package_name = "fleet_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Shahriar Tasnim",
    maintainer_email="112843074+shahriar-tasnim@users.noreply.github.com",
    description="Launch files for the fleet health monitor",
    license="Apache-2.0",
)
