from glob import glob

from setuptools import find_packages, setup

package_name = "fleet_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/models", glob("models/*.xml")),
        ("share/" + package_name + "/layouts", glob("layouts/*.yaml")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Shahriar Tasnim",
    maintainer_email="112843074+shahriar-tasnim@users.noreply.github.com",
    description="MuJoCo AMR robots that publish fleet heartbeats",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "check_model = fleet_sim.check_model:main",
            "robot_node = fleet_sim.robot_node:main",
            "fleet_viewer = fleet_sim.fleet_viewer:main",
            "dispatcher = fleet_sim.dispatcher_node:main",
            "inject_fault = fleet_sim.inject_fault:main",
            "control_panel = fleet_sim.control_panel:main",
            "fleet_layout = fleet_sim.layout_switch:main",
            "bench_recorder = fleet_sim.bench_recorder:main",
            "bench_injector = fleet_sim.bench_injector:main",
        ],
    },
)
