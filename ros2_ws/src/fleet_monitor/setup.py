from setuptools import find_packages, setup

package_name = "fleet_monitor"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Shahriar Tasnim",
    maintainer_email="112843074+shahriar-tasnim@users.noreply.github.com",
    description="ROS 2 node wrapping fleet_core",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "monitor_node = fleet_monitor.monitor_node:main",
            "fleet_alerts = fleet_monitor.alerts_node:main",
        ],
    },
)
