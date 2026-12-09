"""Vision simulée pour le SITL sans Gazebo : publie /vision/cible pour une cible fixe.

Le SITL sans GPS n'a pas de caméra (sitl/README.md). Ce nœud remplace /vision : il connaît la
position de la cible, lit la pose de la Pixhawk simulée et publie ce que la vraie vision
publierait, avec un bruit gaussien et un champ de caméra limité. Il respecte le contrat
/vision/cible, donc /mission ne fait pas la différence.
"""

import math
import random

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from .geometrie import Vecteur, mesure_simulee


class NoeudVisionSimulee(Node):
    def __init__(self):
        super().__init__("vision")
        p = self.declare_parameter
        # Position de la cible par rapport au point de décollage, en ENU, en m.
        self.decalage_cible = [float(v) for v in p("cible_depuis_decollage", [0.4, 0.3]).value]
        self.bruit = p("bruit_m", 0.03).value
        self.demi_champ = math.radians(p("demi_champ_deg", 40.0).value)
        self.hauteur_min = p("hauteur_min", 0.25).value
        self.taux_perte = p("taux_perte", 0.0).value      # proportion d'images sans détection
        pos = p("position_camera", [0.0, 0.0, 0.0]).value
        self.position_camera = Vecteur(*[float(v) for v in pos])
        cadence = p("cadence_hz", 15.0).value
        self.cible = None
        self.pose = None
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._sur_pose,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(PointStamped, "/vision/cible", 10)
        self.create_timer(1.0 / cadence, self._publier)

    def _sur_pose(self, msg):
        self.pose = msg
        if self.cible is None:
            # La cible est placée au sol, relativement à la première position reçue (au sol).
            pp = msg.pose.position
            self.cible = Vecteur(pp.x + self.decalage_cible[0], pp.y + self.decalage_cible[1], pp.z)
            self.get_logger().info(f"Cible simulée en ENU ({self.cible.x:.2f}, {self.cible.y:.2f})")

    def _publier(self):
        if self.pose is None or self.cible is None:
            return
        pp, q = self.pose.pose.position, self.pose.pose.orientation
        drone = Vecteur(pp.x, pp.y, pp.z)
        attitude = (q.x, q.y, q.z, q.w)
        if drone.z - self.cible.z < self.hauteur_min or random.random() < self.taux_perte:
            return
        v = mesure_simulee(self.cible, drone, attitude, self.position_camera)
        if v is None:
            return
        rayon = v - self.position_camera
        if math.atan2(rayon.norme_horizontale(), -rayon.z) > self.demi_champ:
            return
        msg = PointStamped()
        msg.header.stamp = self.pose.header.stamp
        msg.header.frame_id = "base_link"
        msg.point.x = v.x + random.gauss(0.0, self.bruit)
        msg.point.y = v.y + random.gauss(0.0, self.bruit)
        msg.point.z = v.z
        self.pub.publish(msg)


def main():
    rclpy.init()
    noeud = NoeudVisionSimulee()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    finally:
        noeud.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
