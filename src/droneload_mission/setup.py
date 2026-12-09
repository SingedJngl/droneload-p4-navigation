from glob import glob

from setuptools import find_packages, setup

PAQUET = "droneload_mission"

setup(
    name=PAQUET,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PAQUET]),
        ("share/" + PAQUET, ["package.xml"]),
        ("share/" + PAQUET + "/launch", glob("launch/*.py")),
        ("share/" + PAQUET + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Tom Carpanete",
    maintainer_email="tom.carpanete@edu.ece.fr",
    description="Mission DroneLoad : vision ArUco, centrage et atterrissage autonomes",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission = droneload_mission.mission_node:main",
            "vision = droneload_mission.vision_node:main",
            "vision_simulee = droneload_mission.vision_simulee_node:main",
            "calibrer_camera = droneload_mission.calibration_camera:main",
        ],
    },
)
