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

Démarrage et pannes (contrat v5) : avec la caméra du Pi, pas de démarrage sans la bonne
calibration ; si la caméra ne répond pas ou se fige, « ERREUR caméra » sur `/vision/etat`, puis
arrêt du nœud avec le code 1. Une image en erreur est sautée ; ERREURS_MAX de suite valent une
panne, « ERREUR traitement ». Le reste du lancement continue.
"""

import contextlib
import math
import sys
import threading
import time
import traceback

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image, Range
from std_msgs.msg import String

from .detection import DetecteurAruco, Intrinseques, annoter
from .geometrie import Vecteur, ecart_flu


# Caméra figée (contrat v5) : s sans image avant de déclarer la panne. L'ouverture de la caméra
# et le premier réglage demandent plus de temps.
DELAI_IMAGE = 2.0
DELAI_PREMIERE_IMAGE = 10.0
# Images en erreur de suite avant de déclarer la panne : 1 s à 15 images/s.
ERREURS_MAX = 15


class ErreurVision(RuntimeError):
    """Panne qui interdit de continuer : sans vision valable, le nœud s'arrête (contrat v5)."""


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
        # Exposition fixe en µs, 0 = automatique. 10 ms validés le 10/12 : à 4 ms l'éclairage
        # à 50 Hz scintille, et l'automatique monte à 20 ms en salle (flou de bougé en vol).
        self.exposition_us = int(p("exposition_us", 10000).value)
        champ = p("champ_horizontal_deg", 102.0).value
        self.rotation_image = p("rotation_image_deg", 0.0).value
        pos = p("position_camera", [0.0, 0.0, 0.0]).value
        self.position_camera = Vecteur(*[float(v) for v in pos])
        self.source_hauteur = p("source_hauteur", "telemetre").value   # telemetre | aruco
        self.topic_telemetre = p("topic_telemetre", "/mavros/rangefinder_pub").value
        self.decalage_hauteur = p("decalage_hauteur_camera", 0.0).value
        self.cadence_image = p("cadence_image_annotee_hz", 5.0).value

        self.erreur_fatale = None        # texte de la panne, lu par _surveiller
        self.erreurs_de_suite = 0        # images en erreur depuis la dernière image traitée
        self.meta_capture = None         # (ExposureTime en µs, AnalogueGain) de la dernière image
        if fichier_calib:
            try:
                with open(fichier_calib, encoding="utf-8") as f:
                    donnees = yaml.safe_load(f)
            except OSError as e:
                raise ErreurVision(f"fichier de calibration illisible : {fichier_calib} ({e})") from e
            intr = Intrinseques.depuis_yaml(donnees)
            intr = intr.mettre_a_l_echelle(self.largeur, self.hauteur_px)
            capture = (donnees.get("droneload") or {}).get("capture") or {}
            if self.source == "picamera2":
                self._verifier_capture(capture)
            self.get_logger().info(
                f"Calibration {intr.modele} chargée, fx = {intr.K[0, 0]:.1f} px")
        elif self.source == "picamera2":
            # Arrêt franc : sur le grand angle réel, le sténopé de secours se trompe d'environ
            # 8 cm à 1,5 m, et rien ne le signale en vol.
            raise ErreurVision(
                "fichier_calibration manquant. Avec ros2 launch : "
                "fichier_calibration:=/chemin/calibration_imx708_2026-12-09.yaml ; avec ros2 run : "
                "--ros-args -p fichier_calibration:=/chemin/calibration_imx708_2026-12-09.yaml")
        else:
            self.get_logger().warning(
                "Pas de fichier de calibration : sténopé déduit du champ, sans distorsion. "
                "Acceptable en simulation, pas sur le grand angle réel.")
            intr = Intrinseques.depuis_champ(self.largeur, self.hauteur_px, champ)
        ids_acceptes = [int(i) for i in p("ids_acceptes", [0, 1]).value]
        self.detecteur = DetecteurAruco(
            intr,
            p("dictionnaire", "DICT_4X4_50").value,
            ids_acceptes,
            p("taille_marqueur", 0.20).value,
        )

        self.pub_cible = self.create_publisher(PointStamped, "/vision/cible", 10)
        # /vision/cible_<id> (contrat v3) : un publieur par ArUco accepté, créé ici. Raison :
        # traiter() tourne dans le fil de capture, et create_publisher ne doit pas y être appelé.
        self.pubs_id = {i: self.create_publisher(PointStamped, f"/vision/cible_{i}", 10)
                        for i in ids_acceptes}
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
            self.create_timer(0.5, self._surveiller)
            self.t_image, self.delai_image = time.monotonic(), DELAI_PREMIERE_IMAGE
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
        with self._sauter_si_erreur():
            image = self.pont.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self.traiter(image, Time.from_msg(msg.header.stamp))

    def _verifier_capture(self, capture):
        """Refuse une calibration faite dans d'autres conditions : la focale ne vaudrait plus."""
        if not capture:
            self.get_logger().warning(
                "Conditions de capture absentes du fichier de calibration : mode capteur et "
                "lentille non vérifiés.")
            return
        mode = capture.get("mode_capteur")
        if mode is not None and [int(v) for v in mode] != self.taille_capteur:
            raise ErreurVision(
                f"calibration faite en mode capteur {list(mode)}, vision en {self.taille_capteur} : "
                "le champ diffère, l'écart en mètres serait faux.")
        lentille = capture.get("position_lentille")
        if lentille is not None and abs(float(lentille) - float(self.position_lentille)) > 0.01:
            raise ErreurVision(
                f"calibration faite avec la lentille à {float(lentille):.2f}, vision à "
                f"{float(self.position_lentille):.2f} : la focale diffère.")

    def _boucle_capture(self):
        try:
            if self.source == "picamera2":
                self._capture_picamera2()
            else:
                self._capture_v4l2()
        except ErreurVision:
            pass                         # déjà annoncée par _echec ; _surveiller arrête le nœud
        except Exception as e:  # noqa: BLE001 — toute panne de capture doit se voir (contrat v5)
            self._echec(f"ERREUR caméra : {type(e).__name__} : {e}")

    def _image_recue(self):
        # t_image d'abord : _surveiller lit les deux depuis un autre fil.
        self.t_image = time.monotonic()
        self.delai_image = DELAI_IMAGE

    @contextlib.contextmanager
    def _sauter_si_erreur(self):
        """Une image dont le traitement échoue est journalisée puis sautée : une erreur isolée ne
        doit pas couper la vision en vol. ERREURS_MAX de suite valent une panne (contrat v5)."""
        try:
            yield
        except Exception as e:  # noqa: BLE001
            self.erreurs_de_suite += 1
            self.get_logger().error("Image sautée :\n" + traceback.format_exc(),
                                    throttle_duration_sec=2.0)
            if self.erreurs_de_suite >= ERREURS_MAX:
                self._echec(f"ERREUR traitement : {self.erreurs_de_suite} images en erreur de "
                            f"suite ({type(e).__name__} : {e})")
                raise ErreurVision(self.erreur_fatale) from e
        else:
            self.erreurs_de_suite = 0

    def _controles_picamera2(self, disponibles):
        controles = {"FrameRate": float(self.cadence)}
        if "LensPosition" in disponibles:
            # Mise au point fixe : l'autofocus déplacerait la focale calibrée.
            from libcamera import controls
            controles.update(AfMode=controls.AfModeEnum.Manual,
                             LensPosition=float(self.position_lentille))
        if self.exposition_us > 0:
            controles["ExposureTime"] = int(self.exposition_us)
            if "ExposureTimeMode" in disponibles:
                # libcamera 0.5 et plus ignore ExposureTime tant que ExposureTimeMode reste en
                # automatique (1 = Manual).
                from libcamera import controls
                mode = getattr(controls, "ExposureTimeModeEnum", None)
                controles["ExposureTimeMode"] = getattr(mode, "Manual", 1)
        return controles

    def _capture_picamera2(self):
        from picamera2 import Picamera2
        cam = Picamera2()
        try:
            # Mode capteur imposé : sans lui, libcamera prend le mode 1536 × 864 de l'IMX708,
            # recadré au centre du capteur (2/3 du champ seulement).
            config = cam.create_video_configuration(
                main={"size": (self.largeur, self.hauteur_px), "format": "RGB888"},
                raw={"size": tuple(self.taille_capteur)},
                controls=self._controles_picamera2(cam.camera_controls))
            cam.configure(config)
            cam.start()
            while not self._arret.is_set() and rclpy.ok():
                # Attend l'image sans limite de temps : c'est _surveiller qui voit une caméra figée.
                requete = cam.capture_request()
                self._image_recue()
                try:
                    image = requete.make_array("main")
                    meta = requete.get_metadata()
                finally:
                    requete.release()
                self.meta_capture = (meta.get("ExposureTime"), meta.get("AnalogueGain"))
                # SensorTimestamp est en ns sur l'horloge monotone du noyau : on le ramène
                # à l'horloge ROS pour horodater à la capture, comme le demande le contrat.
                age = time.monotonic() - meta.get("SensorTimestamp", time.monotonic_ns()) / 1e9
                stamp = self.get_clock().now() - Duration(seconds=max(age, 0.0))
                with self._sauter_si_erreur():
                    self.traiter(image, stamp)     # RGB888 de Picamera2 = BGR en mémoire
        finally:
            cam.close()

    def _capture_v4l2(self):
        import cv2
        cap = cv2.VideoCapture(int(self.indice_v4l2))
        if not cap.isOpened():
            raise RuntimeError(f"/dev/video{self.indice_v4l2} ne s'ouvre pas")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.largeur)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.hauteur_px)
        echecs = 0
        try:
            while not self._arret.is_set() and rclpy.ok():
                ok, image = cap.read()
                stamp = self.get_clock().now()
                if not ok:
                    # Pas de boucle à vide : une caméra muette pendant 1 s environ est une panne.
                    echecs += 1
                    if echecs >= 30:
                        raise RuntimeError("plus d'image depuis 1 s environ")
                    time.sleep(0.033)
                    continue
                echecs = 0
                self._image_recue()
                with self._sauter_si_erreur():
                    if image.shape[1] != self.largeur or image.shape[0] != self.hauteur_px:
                        image = cv2.resize(image, (self.largeur, self.hauteur_px))
                    self.traiter(image, stamp)
        finally:
            cap.release()

    def _echec(self, texte):
        """Panne : la dire au journal et sur /vision/etat. L'arrêt du nœud suit (ErreurVision)."""
        self.erreur_fatale = texte
        self.get_logger().error(texte)
        self.pub_texte.publish(String(data=texte))

    def _surveiller(self):
        # Appelé par l'exécuteur ROS : l'exception remonte jusqu'à main(), qui arrête le nœud.
        if not self.erreur_fatale and time.monotonic() - self.t_image > self.delai_image:
            self._echec(f"ERREUR caméra : aucune image depuis {self.delai_image:.0f} s")
        if self.erreur_fatale:
            raise ErreurVision(self.erreur_fatale)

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
            pub = self.pubs_id.get(d.identifiant)    # le détecteur ne rend que les ids acceptés
            if pub is not None:
                pub.publish(self._point(v, stamp))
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
            texte = (f"{self.compteur / (maintenant - self.t_stats):.1f} images/s, "
                     f"détection {np.median(lat):.0f} ms (médiane), {lat.max():.0f} ms (max)")
            if self.meta_capture is not None and self.meta_capture[0] is not None:
                # Exposition lue sur la caméra : prouve que la consigne est appliquée.
                texte += f", exposition {self.meta_capture[0]} µs"
                if self.meta_capture[1] is not None:
                    texte += f", gain {self.meta_capture[1]:.1f}"
            self.get_logger().info(texte)
            self.compteur, self.t_stats, self.latences = 0, maintenant, []

    def destroy_node(self):
        if hasattr(self, "_arret"):
            self._arret.set()
        super().destroy_node()


def main():
    rclpy.init()
    noeud = None
    code = 0
    try:
        noeud = NoeudVision()
        rclpy.spin(noeud)
    except ErreurVision as e:
        # Arrêt franc (contrat v5) : message en clair dans le terminal du lancement, code 1.
        get_logger("vision").fatal(f"ARRÊT de /vision : {e}")
        code = 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if noeud is not None:
            noeud.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if code:
        sys.exit(code)


if __name__ == "__main__":
    main()
