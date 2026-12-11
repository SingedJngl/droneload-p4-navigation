"""Mission en SITL.

ArUco simulés (avant, droite, en m depuis le décollage) :
- mission 1 : ArUco 0 à 1,5 m devant ;
- mission 2 : ArUco 1 à 1,2 m devant et 0,3 m à gauche, ArUco 0 à 1,8 m devant et 0,4 m à droite ;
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
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CIBLES = {"1": [0.0, 1.5, 0.0], "2": [1.0, 1.2, -0.3, 0.0, 1.8, 0.4], "3": [0.0, 1.5, 0.0],
          "4": [0.0, 0.0, 0.0]}


def vision_simulee(contexte, reglages):
    if LaunchConfiguration("vision").perform(contexte) != "simulee":
        return []
    texte = LaunchConfiguration("cibles").perform(contexte)
    cibles = ([float(v) for v in texte.strip("[] ").split(",")] if texte
              else CIBLES[LaunchConfiguration("mission").perform(contexte)])
    return [Node(
        package="droneload_mission", executable="vision_simulee", name="vision", output="screen",
        parameters=[reglages, {"bruit_m": float(LaunchConfiguration("bruit_m").perform(contexte)),
                               "cibles": cibles}],
    )]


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
        OpaqueFunction(function=vision_simulee, args=[reglages]),
        Node(
            package="droneload_mission", executable="vision", name="vision", output="screen",
            condition=LaunchConfigurationEquals("vision", "gazebo"),
            # Caméra Gazebo : sténopé parfait, haut de l'image vers l'avant, 1536 × 864, 102°.
            # Sa pose vient de sitl/gazebo/terrain.yaml (drone.camera.position), pas du drone réel :
            # mission.yaml porte la pose de la caméra réelle (position et rotation), qui fausserait la mesure ici.
            parameters=[reglages, {"source": "ros", "topic_image": "/camera/image",
                                   "source_hauteur": "aruco", "rotation_image_deg": 0.0,
                                   "position_camera": [0.10, 0.0, -0.07]}],
        ),
        Node(
            package="droneload_mission", executable="mission", name="mission", output="screen",
            parameters=[reglages, {"mission": LaunchConfiguration("mission"),
                                   "methode_pose": LaunchConfiguration("methode_pose"),
                                   "demarrage_auto": LaunchConfiguration("demarrage_auto")}],
        ),
    ])
