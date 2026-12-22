"""Vision simulée pour le SITL sans Gazebo : publie /vision/cible_<id> pour des ArUco fixes.

Le SITL sans GPS n'a pas de caméra (sitl/README.md). Ce nœud remplace /vision : il connaît la
position des ArUco, lit la pose de la Pixhawk simulée et publie ce que la vraie vision
publierait, avec un bruit gaussien et le champ rectangulaire du Camera Module 3 Wide
(102° × 67°). Il respecte le contrat, donc /mission ne fait pas la différence : `/vision/etat`
compris, publié à chaque pas, même avant la première pose.

Paramètre `cibles` : liste plate [id, avant, droite, id, avant, droite, ...], en mètres, par
rapport au point de décollage et au cap du drone au décollage.
"""

import math
import random

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from .geometrie import Vecteur, dans_le_champ, lacet_quaternion, mesure_simulee


class NoeudVisionSimulee(Node):
    def __init__(self):
        super().__init__("vision")
        p = self.declare_parameter
        plat = [float(v) for v in p("cibles", [0.0, 1.5, 0.0]).value]
        if len(plat) % 3:
            raise ValueError("cibles : liste de triplets id, avant, droite")
        self.relatives = [(int(plat[i]), plat[i + 1], plat[i + 2]) for i in range(0, len(plat), 3)]
        self.bruit = p("bruit_m", 0.03).value
        self.champ_largeur = p("champ_horizontal_deg", 102.0).value / 2
        self.champ_hauteur = p("champ_vertical_deg", 67.0).value / 2
        self.rotation_image = p("rotation_image_deg", 0.0).value
        self.hauteur_min = p("hauteur_min", 0.25).value
        self.taux_perte = p("taux_perte", 0.0).value      # proportion d'images sans détection
        pos = p("position_camera", [0.0, 0.0, 0.0]).value
        self.position_camera = Vecteur(*[float(v) for v in pos])
        cadence = p("cadence_hz", 15.0).value
        self.cibles = None
        self.pose = None
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._sur_pose,
                                 qos_profile_sensor_data)
        self.pubs = {i: self.create_publisher(PointStamped, f"/vision/cible_{i}", 10)
                     for i, _, _ in self.relatives}
        self.pub_proche = self.create_publisher(PointStamped, "/vision/cible", 10)
        self.pub_texte = self.create_publisher(String, "/vision/etat", 10)
        self.create_timer(1.0 / cadence, self._publier)

    def _sur_pose(self, msg):
        self.pose = msg
        if self.cibles is None:
            # Les ArUco sont placés au sol, relativement à la première pose reçue (au sol).
            pp, q = msg.pose.position, msg.pose.orientation
            lacet = lacet_quaternion((q.x, q.y, q.z, q.w))
            c, s = math.cos(lacet), math.sin(lacet)
            self.cibles = {}
            for i, avant, droite in self.relatives:
                gauche = -droite
                self.cibles[i] = Vecteur(pp.x + avant * c - gauche * s,
                                         pp.y + avant * s + gauche * c, pp.z)
                self.get_logger().info(f"ArUco {i} simulé en ENU ({self.cibles[i].x:.2f}, "
                                       f"{self.cibles[i].y:.2f})")

    def _publier(self):
        # L'état part à chaque pas : /mission l'exige avant d'armer (contrat v5). Sans GPS, la
        # première pose n'arrive qu'après /mission/demarrer : ne pas l'attendre.
        vus = self._publier_cibles()
        texte = ", ".join(f"ArUco {i} vu" for i in vus) if vus else "aucun ArUco vu"
        self.pub_texte.publish(String(data=texte))

    def _publier_cibles(self):
        """Publie les ArUco visibles et rend leurs identifiants."""
        vus = []
        if self.pose is None or self.cibles is None:
            return vus
        pp, q = self.pose.pose.position, self.pose.pose.orientation
        drone = Vecteur(pp.x, pp.y, pp.z)
        attitude = (q.x, q.y, q.z, q.w)
        meilleur = None
        for i, cible in self.cibles.items():
            if drone.z - cible.z < self.hauteur_min or random.random() < self.taux_perte:
                continue
            v = mesure_simulee(cible, drone, attitude, self.position_camera)
            if v is None or not dans_le_champ(v - self.position_camera, self.champ_largeur,
                                              self.champ_hauteur, self.rotation_image):
                continue
            msg = PointStamped()
            msg.header.stamp = self.pose.header.stamp
            msg.header.frame_id = "base_link"
            msg.point.x = v.x + random.gauss(0.0, self.bruit)
            msg.point.y = v.y + random.gauss(0.0, self.bruit)
            msg.point.z = v.z
            self.pubs[i].publish(msg)
            vus.append(i)
            r = v - self.position_camera
            score = r.norme_horizontale() / -r.z
            if meilleur is None or score < meilleur[0]:
                meilleur = (score, msg)
        if meilleur is not None:
            self.pub_proche.publish(meilleur[1])
        return vus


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
