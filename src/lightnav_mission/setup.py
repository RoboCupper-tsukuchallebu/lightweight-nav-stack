import glob

from setuptools import find_packages, setup

PACKAGE_NAME = "lightnav_mission"

setup(
    name=PACKAGE_NAME,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE_NAME]),
        ("share/" + PACKAGE_NAME, ["package.xml"]),
        ("share/" + PACKAGE_NAME + "/launch", glob.glob("launch/*.py")),
    ],
    install_requires=["setuptools", "pyyaml"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="lightnav maintainers",
    maintainer_email="maintainers@example.com",
    description="Mission manager, state machine and waypoint CLIs for lightnav",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission_node = lightnav_mission.mission_node:main",
            "send_waypoints = lightnav_mission.send_waypoints:main",
            "record_waypoints = lightnav_mission.record_waypoints:main",
            "gamepad_waypoints = lightnav_mission.gamepad_waypoints:main",
            "gamepad_mission_buttons = lightnav_mission.gamepad_mission_buttons:main",
            "refine_waypoints = lightnav_mission.refine_waypoints:main",
            "trajectory_to_waypoints = lightnav_mission.trajectory_to_waypoints:main",
        ],
    },
)
