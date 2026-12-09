"""Mission en SITL. MAVROS, vision et mission ; ArduPilot SITL se lance à part (sitl/README.md).

Sans Gazebo (navigation sans GPS), vision simulée :
    ros2 launch droneload_mission sitl.launch.py
Avec Gazebo, vraie détection sur la caméra simulée :
    ros2 launch droneload_mission sitl.launch.py vision:=gazebo
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    paquet = get_package_share_directory("droneload_mission")
    mavros = get_package_share_directory("mavros")
    reglages = os.path.join(paquet, "config", "mission.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("fcu_url", default_value="udp://:14551@"),
        DeclareLaunchArgument("methode", default_value="A"),
        DeclareLaunchArgument("vision", default_value="simulee", description="simulee | gazebo"),
        DeclareLaunchArgument("bruit_m", default_value="0.03"),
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
        Node(
            package="droneload_mission", executable="vision_simulee", name="vision", output="screen",
            condition=LaunchConfigurationEquals("vision", "simulee"),
            parameters=[reglages, {"bruit_m": LaunchConfiguration("bruit_m")}],
        ),
        Node(
            package="droneload_mission", executable="vision", name="vision", output="screen",
            condition=LaunchConfigurationEquals("vision", "gazebo"),
            # Caméra Gazebo : sténopé parfait, haut de l'image vers l'avant, 1536 × 864, 102°.
            parameters=[reglages, {"source": "ros", "topic_image": "/camera/image",
                                   "source_hauteur": "aruco"}],
        ),
        Node(
            package="droneload_mission", executable="mission", name="mission", output="screen",
            parameters=[reglages, {"methode": LaunchConfiguration("methode"),
                                   "demarrage_auto": LaunchConfiguration("demarrage_auto")}],
        ),
    ])
