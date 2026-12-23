"""Mission en SITL.

ArUco simulés (avant, droite, en m depuis le décollage) :
- mission 1 : ArUco 0 à 1,5 m devant ;
- mission 2 : ArUco 0 au point de décollage (sous le drone), ArUco 1 collé à 0,30 m devant (sans recherche) ;
- mission 3 : ArUco 0 à 1,5 m devant, ignoré par la mission (pas de vision) ;
- mission 4 : ArUco 0 au point de décollage, sous le drone.
Autre placement : argument `cibles:="[1, 1.0, 0.0, 0, 2.0, 0.5]"`.
 MAVROS, vision et mission ; ArduPilot SITL se lance à part (sitl/README.md).

Sans Gazebo (navigation sans GPS), vision simulée :
    ros2 launch droneload_mission sitl.launch.py
Avec Gazebo, vraie détection sur la caméra simulée :
    ros2 launch droneload_mission sitl.launch.py vision:=gazebo
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from droneload_mission.parametres import charger_parametres


CIBLES = {"1": [0.0, 1.5, 0.0], "2": [1.0, 0.30, 0.0, 0.0, 0.0, 0.0], "3": [0.0, 1.5, 0.0],
          "4": [0.0, 0.0, 0.0]}
# Pose de la caméra Gazebo : sitl/gazebo/terrain.yaml (drone.camera.position), pas le drone réel.
POSITION_CAMERA_GAZEBO = [0.10, 0.0, -0.07]


def _noeuds_mission(contexte, reglages):
    mode_vision = LaunchConfiguration("vision").perform(contexte)
    mission = LaunchConfiguration("mission").perform(contexte)
    noeuds = []
    surcharges_mission = {}
    if mode_vision == "simulee":
        texte = LaunchConfiguration("cibles").perform(contexte)
        cibles = [float(v) for v in texte.strip("[] ").split(",")] if texte else CIBLES[mission]
        noeuds.append(Node(
            package="droneload_mission", executable="vision_simulee", name="vision", output="screen",
            parameters=[charger_parametres(reglages, "vision", {
                "bruit_m": float(LaunchConfiguration("bruit_m").perform(contexte)),
                "cibles": cibles,
            })],
        ))
    elif mode_vision == "gazebo":
        # Caméra Gazebo : sténopé parfait, haut de l'image vers l'avant, 1536 × 864, 102°.
        # Même position de caméra pour /vision et /mission : le contrat
        # (docs/interface-vision-mission.md) veut une seule valeur, lue par les deux nœuds, et
        # /mission s'en sert pour corriger l'écart de l'attitude.
        noeuds.append(Node(
            package="droneload_mission", executable="vision", name="vision", output="screen",
            parameters=[charger_parametres(reglages, "vision", {
                "source": "ros",
                "topic_image": "/camera/image",
                "source_hauteur": "aruco",
                "rotation_image_deg": 0.0,
                "position_camera": POSITION_CAMERA_GAZEBO,
            })],
        ))
        surcharges_mission["position_camera"] = POSITION_CAMERA_GAZEBO
    demarrage = LaunchConfiguration("demarrage_auto").perform(contexte).lower() in ("true", "1", "oui")
    surcharges_mission.update({
        "mission": int(mission),
        "methode_pose": LaunchConfiguration("methode_pose").perform(contexte),
        "demarrage_auto": demarrage,
    })
    noeuds.append(Node(
        package="droneload_mission", executable="mission", name="mission", output="screen",
        parameters=[charger_parametres(reglages, "mission", surcharges_mission)],
    ))
    return noeuds


def generate_launch_description():
    paquet = get_package_share_directory("droneload_mission")
    mavros = get_package_share_directory("mavros")
    reglages = os.path.join(paquet, "config", "mission.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("fcu_url", default_value="udp://:14551@"),
        DeclareLaunchArgument("mission", default_value="1", description="1 posé, 2 largage puis posé, 3 posé sur place, 4 posé sur l'ArUco 0 sous le drone"),
        DeclareLaunchArgument("methode_pose", default_value="A"),
        DeclareLaunchArgument("vision", default_value="simulee", description="simulee | gazebo"),
        DeclareLaunchArgument("bruit_m", default_value="0.03"),
        DeclareLaunchArgument("cibles", default_value=""),
        DeclareLaunchArgument("demarrage_auto", default_value="false"),

        Node(
            package="mavros", executable="mavros_node", output="screen",
            parameters=[
                os.path.join(mavros, "launch", "apm_pluginlists.yaml"),
                os.path.join(mavros, "launch", "apm_config.yaml"),
                os.path.join(paquet, "config", "mavros.yaml"),
                {"fcu_url": LaunchConfiguration("fcu_url"), "gcs_url": "",
                 "tgt_system": 1, "tgt_component": 1, "fcu_protocol": "v2.0"},
            ],
        ),
        OpaqueFunction(function=_noeuds_mission, args=[reglages]),
    ])
