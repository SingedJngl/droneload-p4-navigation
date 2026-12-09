"""Nœud /vision : détecte l'ArUco et publie l'écart cible − drone sur /vision/cible.

Contrat : docs/interface-vision-mission.md. Résumé :
- `/vision/cible_<id>` pour chaque ArUco accepté vu, et `/vision/cible` pour le plus proche du
  centre de l'image ; geometry_msgs/PointStamped, repère `base_link` (FLU), en mètres, horodaté
  à la capture. z vaut moins la hauteur utilisée pour la conversion ;
- rien n'est publié quand un ArUco n'est pas vu.

Sources d'image (paramètre `source`) :
- `picamera2` : Camera Module 3 sur le Pi 5, sans ROS entre la caméra et la détection ;
- `ros` : topic sensor_msgs/Image (caméra Gazebo `/camera/image`) ;
- `v4l2` : webcam ou caméra exposée en /dev/videoN, pour les essais sur PC.
"""

import math
import threading
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image, Range
from std_msgs.msg import String

from .detection import DetecteurAruco, Intrinseques, annoter
from .geometrie import Vecteur, ecart_flu


class NoeudVision(Node):
    def __init__(self):
        super().__init__("vision")
        p = self.declare_parameter
        self.source = p("source", "picamera2").value
        self.topic_image = p("topic_image", "/camera/image").value
        self.indice_v4l2 = p("indice_v4l2", 0).value
        self.largeur = p("largeur", 1536).value
        self.hauteur_px = p("hauteur_px", 864).value
        self.cadence = p("cadence_hz", 15.0).value
        fichier_calib = p("fichier_calibration", "").value
        # Mode capteur et mise au point : identiques à ceux de la calibration (calibrer_camera).
        self.taille_capteur = [int(v) for v in p("taille_capteur", [2304, 1296]).value]
        self.position_lentille = p("position_lentille", 0.8).value
        champ = p("champ_horizontal_deg", 102.0).value
        self.rotation_image = p("rotation_image_deg", 0.0).value
        pos = p("position_camera", [0.0, 0.0, 0.0]).value
        self.position_camera = Vecteur(*[float(v) for v in pos])
        self.source_hauteur = p("source_hauteur", "telemetre").value   # telemetre | aruco
        self.topic_telemetre = p("topic_telemetre", "/mavros/distance_sensor/rangefinder_pub").value
        self.decalage_hauteur = p("decalage_hauteur_camera", 0.0).value
        self.cadence_image = p("cadence_image_annotee_hz", 5.0).value

        if fichier_calib:
            with open(fichier_calib, encoding="utf-8") as f:
                donnees = yaml.safe_load(f)
            intr = Intrinseques.depuis_yaml(donnees)
            intr = intr.mettre_a_l_echelle(self.largeur, self.hauteur_px)
            capture = (donnees.get("droneload") or {}).get("capture") or {}
            if self.source == "picamera2" and capture.get("mode_capteur") not in (None, self.taille_capteur):
                self.get_logger().error(
                    f"Calibration faite en mode capteur {capture['mode_capteur']}, vision en "
                    f"{self.taille_capteur} : le champ diffère, l'écart en mètres sera faux.")
            self.get_logger().info(
                f"Calibration {intr.modele} chargée, fx = {intr.K[0, 0]:.1f} px")
        else:
            self.get_logger().warning(
                "Pas de fichier de calibration : sténopé déduit du champ, sans distorsion. "
                "Acceptable en simulation, pas sur le grand angle réel.")
            intr = Intrinseques.depuis_champ(self.largeur, self.hauteur_px, champ)
        self.detecteur = DetecteurAruco(
            intr,
            p("dictionnaire", "DICT_4X4_50").value,
            p("ids_acceptes", [0, 1]).value,
            p("taille_marqueur", 0.20).value,
        )

        self.pub_cible = self.create_publisher(PointStamped, "/vision/cible", 10)
        self.pubs_id = {}
        self.pub_image = self.create_publisher(CompressedImage, "/vision/image_annotee/compressed", 1)
        self.pub_texte = self.create_publisher(String, "/vision/etat", 10)

        self.telemetre = None            # (distance, temps de réception)
        self.create_subscription(Range, self.topic_telemetre, self._sur_telemetre,
                                 qos_profile_sensor_data)
        self.t_image_annotee = 0.0
        self.compteur = 0
        self.t_stats = time.monotonic()
        self.latences = []

        if self.source == "ros":
            from cv_bridge import CvBridge
            self.pont = CvBridge()
            self.create_subscription(Image, self.topic_image, self._sur_image_ros,
                                     qos_profile_sensor_data)
        elif self.source in ("picamera2", "v4l2"):
            self._arret = threading.Event()
            self._fil = threading.Thread(target=self._boucle_capture, daemon=True)
            self._fil.start()
        else:
            raise ValueError(f"source inconnue : {self.source}")
        self.get_logger().info(f"Vision prête, source {self.source}, hauteur par {self.source_hauteur}")

    # ------------------------------------------------------------ entrées

    def _sur_telemetre(self, msg):
        if msg.min_range <= msg.range <= msg.max_range and math.isfinite(msg.range):
            self.telemetre = (float(msg.range), self.get_clock().now())

    def _sur_image_ros(self, msg):
        image = self.pont.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        self.traiter(image, Time.from_msg(msg.header.stamp))

    def _boucle_capture(self):
        if self.source == "picamera2":
            from picamera2 import Picamera2
            cam = Picamera2()
            controles = {"FrameRate": float(self.cadence)}
            if "LensPosition" in cam.camera_controls:
                # Mise au point fixe : l'autofocus déplacerait la focale calibrée.
                from libcamera import controls
                controles.update(AfMode=controls.AfModeEnum.Manual,
                                 LensPosition=float(self.position_lentille))
            # Mode capteur imposé : sans lui, libcamera prend le mode 1536 × 864 de l'IMX708,
            # recadré au centre du capteur (2/3 du champ seulement).
            config = cam.create_video_configuration(
                main={"size": (self.largeur, self.hauteur_px), "format": "RGB888"},
                raw={"size": tuple(self.taille_capteur)},
                controls=controles)
            cam.configure(config)
            cam.start()
            try:
                while not self._arret.is_set() and rclpy.ok():
                    requete = cam.capture_request()
                    try:
                        image = requete.make_array("main")
                        meta = requete.get_metadata()
                    finally:
                        requete.release()
                    # SensorTimestamp est en ns sur l'horloge monotone du noyau : on le ramène
                    # à l'horloge ROS pour horodater à la capture, comme le demande le contrat.
                    age = time.monotonic() - meta.get("SensorTimestamp", time.monotonic_ns()) / 1e9
                    stamp = self.get_clock().now() - Duration(seconds=max(age, 0.0))
                    self.traiter(image, stamp)     # RGB888 de Picamera2 = BGR en mémoire
            finally:
                cam.stop()
        else:
            import cv2
            cap = cv2.VideoCapture(int(self.indice_v4l2))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.largeur)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.hauteur_px)
            while not self._arret.is_set() and rclpy.ok():
                ok, image = cap.read()
                stamp = self.get_clock().now()
                if ok:
                    if image.shape[1] != self.largeur or image.shape[0] != self.hauteur_px:
                        image = cv2.resize(image, (self.largeur, self.hauteur_px))
                    self.traiter(image, stamp)
            cap.release()

    # ---------------------------------------------------------- traitement

    def hauteur(self, detection):
        """Hauteur de la caméra au-dessus du sol, et sa source."""
        if self.source_hauteur == "telemetre" and self.telemetre is not None:
            distance, t = self.telemetre
            if (self.get_clock().now() - t).nanoseconds < 0.5e9:
                return distance + self.decalage_hauteur, "télémètre"
        if detection.hauteur_pnp is not None:
            return detection.hauteur_pnp, "taille ArUco"
        return None, "aucune"

    def traiter(self, image, stamp):
        debut = time.monotonic()
        detections = self.detecteur.detecter(image)
        textes = []
        ecarts = {}
        for d in detections:
            h, origine = self.hauteur(d)
            if h is None or h <= 0.05:
                textes.append(f"ArUco {d.identifiant} vu, hauteur inconnue")
                continue
            v = ecart_flu(d.centre_norm[0], d.centre_norm[1], h,
                          self.position_camera, self.rotation_image)
            ecarts[d.identifiant] = (d, v)
            msg = self._point(v, stamp)
            self._publieur(d.identifiant).publish(msg)
            textes.append(f"ArUco {d.identifiant} : avant {v.x * 100:+.0f} cm, "
                          f"gauche {v.y * 100:+.0f} cm, h {h:.2f} m ({origine})")
        if ecarts:
            # /vision/cible (contrat v2) : l'ArUco accepté le plus proche du centre de l'image.
            d, v = min(ecarts.values(),
                       key=lambda dv: dv[0].centre_norm[0] ** 2 + dv[0].centre_norm[1] ** 2)
            self.pub_cible.publish(self._point(v, stamp))
        texte = " | ".join(textes) if textes else "aucun ArUco vu"
        self.pub_texte.publish(String(data=texte))
        self.latences.append(time.monotonic() - debut)
        self.compteur += 1
        self._publier_image(image, detections, texte, stamp)
        self._statistiques()

    def _publieur(self, ident):
        """/vision/cible_<id> (contrat v3), créé au premier passage de l'ArUco."""
        if ident not in self.pubs_id:
            self.pubs_id[ident] = self.create_publisher(PointStamped, f"/vision/cible_{ident}", 10)
        return self.pubs_id[ident]

    @staticmethod
    def _point(v, stamp):
        msg = PointStamped()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = "base_link"
        msg.point.x, msg.point.y, msg.point.z = v.x, v.y, v.z
        return msg

    def _publier_image(self, image, detections, texte, stamp):
        if self.cadence_image <= 0 or self.pub_image.get_subscription_count() == 0:
            return
        maintenant = time.monotonic()
        if maintenant - self.t_image_annotee < 1.0 / self.cadence_image:
            return
        self.t_image_annotee = maintenant
        import cv2
        annotee = annoter(image, detections, texte)
        petite = cv2.resize(annotee, (annotee.shape[1] // 2, annotee.shape[0] // 2))
        ok, jpeg = cv2.imencode(".jpg", petite, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            msg = CompressedImage()
            msg.header.stamp = stamp.to_msg()
            msg.header.frame_id = "camera"
            msg.format = "jpeg"
            msg.data = jpeg.tobytes()
            self.pub_image.publish(msg)

    def _statistiques(self):
        maintenant = time.monotonic()
        if maintenant - self.t_stats >= 5.0:
            lat = np.array(self.latences) * 1000
            self.get_logger().info(
                f"{self.compteur / (maintenant - self.t_stats):.1f} images/s, "
                f"détection {np.median(lat):.0f} ms (médiane), {lat.max():.0f} ms (max)")
            self.compteur, self.t_stats, self.latences = 0, maintenant, []

    def destroy_node(self):
        if hasattr(self, "_arret"):
            self._arret.set()
        super().destroy_node()


def main():
    rclpy.init()
    noeud = NoeudVision()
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
