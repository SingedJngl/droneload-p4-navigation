"""Lance MAVROS, /vision et /mission sur le Pi 5 (un seul launch file, critère de P4-05).

    ros2 launch droneload_mission drone.launch.py
    ros2 launch droneload_mission drone.launch.py mission:=1
    ros2 launch droneload_mission drone.launch.py mission:=2 gcs_url:=udp://@IP_DU_PC:14550
    ros2 launch droneload_mission drone.launch.py mission:=3   # décollage et posé sur place
    ros2 launch droneload_mission drone.launch.py mission:=4   # décollage et posé sur l'ArUco 0

La mission attend ensuite `ros2 service call /mission/demarrer std_srvs/srv/Trigger`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from droneload_mission.parametres import charger_parametres


def _noeuds_mission(contexte):
    reglages = LaunchConfiguration("reglages").perform(contexte)
    params_vision = charger_parametres(reglages, "vision", {
        "source": LaunchConfiguration("source").perform(contexte),
        "fichier_calibration": LaunchConfiguration("fichier_calibration").perform(contexte),
    })
    params_mission = charger_parametres(reglages, "mission", {
        "mission": int(LaunchConfiguration("mission").perform(contexte)),
        "methode_pose": LaunchConfiguration("methode_pose").perform(contexte),
    })
    return [
        Node(package="droneload_mission", executable="vision", name="vision",
             output="screen", parameters=[params_vision]),
        Node(package="droneload_mission", executable="mission", name="mission",
             output="screen", parameters=[params_mission]),
    ]


def generate_launch_description():
    paquet = get_package_share_directory("droneload_mission")
    mavros = get_package_share_directory("mavros")

    return LaunchDescription([
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyAMA0:921600",
                              description="UART du Pi relié à TELEM2 (débit à aligner sur SERIAL2_BAUD)"),
        DeclareLaunchArgument("gcs_url", default_value="",
                              description="relais vers Mission Planner, ex. udp://@IP_DU_PC:14550"),
        DeclareLaunchArgument("mission", default_value="1", description="1 posé, 2 largage puis posé (ArUco 0 et 1 collés, sans recherche), 3 décollage et posé sur place, "
                                          "4 décollage et posé sur l'ArUco 0 sans recherche"),
        DeclareLaunchArgument("methode_pose", default_value="A"),
        DeclareLaunchArgument("source", default_value="picamera2"),
        DeclareLaunchArgument("fichier_calibration", default_value="",
                              description="calibration de la caméra, obligatoire avec source:=picamera2 "
                                          "(sinon /vision refuse de démarrer)"),
        DeclareLaunchArgument("avec_mavros", default_value="true"),
        DeclareLaunchArgument("reglages", default_value=os.path.join(paquet, "config", "mission.yaml")),

        Node(
            package="mavros", executable="mavros_node", output="screen",
            condition=IfCondition(LaunchConfiguration("avec_mavros")),
            parameters=[
                os.path.join(mavros, "launch", "apm_pluginlists.yaml"),
                os.path.join(mavros, "launch", "apm_config.yaml"),
                os.path.join(paquet, "config", "mavros.yaml"),
                {"fcu_url": LaunchConfiguration("fcu_url"),
                 "gcs_url": LaunchConfiguration("gcs_url"),
                 "tgt_system": 1, "tgt_component": 1, "fcu_protocol": "v2.0"},
            ],
        ),
        OpaqueFunction(function=_noeuds_mission),
    ])
