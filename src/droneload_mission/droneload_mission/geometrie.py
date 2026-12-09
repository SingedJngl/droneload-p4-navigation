"""Géométrie de la mesure vision, sans ROS.

Repères employés :

- caméra (OpenCV) : x à droite de l'image, y vers le bas de l'image, z le long de l'axe optique ;
- base_link (FLU) : x vers l'avant du drone, y vers la gauche, z vers le haut. C'est le repère de
  `/vision/cible` ;
- FRD : x avant, y droite, z bas. C'est le repère du message MAVLink LANDING_TARGET (BODY_FRD) ;
- ENU local : x est, y nord, z haut. C'est le repère de `/mavros/local_position/pose`.

La caméra est pointée vers le sol. `rotation_image_deg` est l'angle entre l'avant du drone et le
haut de l'image, compté positif vers la droite (sens horaire vu du dessus). Il vaut 0 quand le
haut de l'image regarde l'avant du drone, comme dans la simulation Gazebo.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Vecteur:
    x: float
    y: float
    z: float

    def __add__(self, autre):
        return Vecteur(self.x + autre.x, self.y + autre.y, self.z + autre.z)

    def __sub__(self, autre):
        return Vecteur(self.x - autre.x, self.y - autre.y, self.z - autre.z)

    def __mul__(self, k):
        return Vecteur(self.x * k, self.y * k, self.z * k)

    def norme(self):
        return math.sqrt(self.x ** 2 + self.y ** 2 + self.z ** 2)

    def norme_horizontale(self):
        return math.hypot(self.x, self.y)


def rayon_camera_vers_flu(xn, yn, rotation_image_deg=0.0):
    """Rayon d'un point image normalisé (xn, yn), exprimé en base_link (FLU).

    (xn, yn) sont les coordonnées normalisées et corrigées de la distorsion : (u - cx) / fx et
    (v - cy) / fy. Le rayon a une composante verticale de -1 (il descend d'un mètre par mètre de
    hauteur), pour une caméra pointée vers le sol.
    """
    avant_image = -yn            # le haut de l'image (yn < 0) est devant
    droite_image = xn
    psi = math.radians(rotation_image_deg)
    avant = avant_image * math.cos(psi) - droite_image * math.sin(psi)
    droite = avant_image * math.sin(psi) + droite_image * math.cos(psi)
    return Vecteur(avant, -droite, -1.0)


def ecart_flu(xn, yn, hauteur, position_camera=Vecteur(0.0, 0.0, 0.0), rotation_image_deg=0.0):
    """Écart cible − centre du drone, en base_link (FLU), en mètres.

    `hauteur` est la distance mesurée par le télémètre le long de l'axe vertical du drone. La
    mesure n'est pas corrigée de l'attitude : c'est volontaire. ArduPilot corrige lui-même avec
    l'attitude au moment de la capture (méthode A), et `/mission` le fait en méthode B.
    """
    if hauteur <= 0.0:
        raise ValueError("hauteur négative ou nulle")
    return position_camera + rayon_camera_vers_flu(xn, yn, rotation_image_deg) * hauteur


def flu_vers_frd(v):
    return Vecteur(v.x, -v.y, -v.z)


def angles_landing_target(v_flu):
    """Angles angle_x, angle_y du message LANDING_TARGET pour une cible vue en v_flu.

    ArduPilot reconstruit la ligne de visée en FRD par (-tan(angle_y), tan(angle_x), 1) (lu dans
    AC_PrecLand_MAVLink.cpp, tag Copter-4.7.2). On inverse cette formule.
    """
    frd = flu_vers_frd(v_flu)
    if frd.z <= 0.0:
        raise ValueError("cible au-dessus du drone")
    return math.atan2(frd.y, frd.z), math.atan2(-frd.x, frd.z)


def tourner_quaternion(q, v):
    """Applique la rotation du quaternion q = (x, y, z, w) au vecteur v."""
    qx, qy, qz, qw = q
    # v' = v + 2 w (q × v) + 2 q × (q × v)
    cx = qy * v.z - qz * v.y
    cy = qz * v.x - qx * v.z
    cz = qx * v.y - qy * v.x
    ccx = qy * cz - qz * cy
    ccy = qz * cx - qx * cz
    ccz = qx * cy - qy * cx
    return Vecteur(v.x + 2 * (qw * cx + ccx), v.y + 2 * (qw * cy + ccy), v.z + 2 * (qw * cz + ccz))


def lacet_quaternion(q):
    qx, qy, qz, qw = q
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def ecart_horizontal_enu(v_flu, attitude, position_camera=Vecteur(0.0, 0.0, 0.0)):
    """Écart horizontal cible − drone en ENU, corrigé du roulis et du tangage.

    `v_flu` vient de `/vision/cible`, `attitude` est l'orientation ENU de MAVROS au moment de la
    capture. On reprend la direction du rayon caméra, on la tourne en ENU, puis on la prolonge
    jusqu'au sol, dont la hauteur sous la caméra vaut la mesure du télémètre projetée sur la
    verticale.
    """
    rayon = v_flu - position_camera
    distance = -rayon.z                       # mesure du télémètre le long de l'axe du drone
    if distance <= 0.0:
        raise ValueError("rayon qui ne descend pas")
    rayon_enu = tourner_quaternion(attitude, rayon)
    axe_bas_enu = tourner_quaternion(attitude, Vecteur(0.0, 0.0, -1.0))
    hauteur_verticale = distance * (-axe_bas_enu.z)
    if rayon_enu.z >= -1e-6:
        raise ValueError("rayon horizontal après rotation")
    t = hauteur_verticale / -rayon_enu.z
    camera_enu = tourner_quaternion(attitude, position_camera)
    ecart = camera_enu + rayon_enu * t
    return ecart.x, ecart.y


def saturer(vx, vy, vmax):
    n = math.hypot(vx, vy)
    if n <= vmax or n == 0.0:
        return vx, vy
    return vx * vmax / n, vy * vmax / n


def conjuguer(q):
    qx, qy, qz, qw = q
    return (-qx, -qy, -qz, qw)


def mesure_simulee(cible_enu, drone_enu, attitude, position_camera=Vecteur(0.0, 0.0, 0.0)):
    """Ce que publierait la vision pour une cible au sol connue, sans bruit (vision simulée).

    Reproduit la chaîne réelle : rayon caméra en base_link, mis à l'échelle par la distance du
    télémètre le long de l'axe vertical du drone. Rend None si la cible n'est pas sous le drone.
    """
    camera_enu = drone_enu + tourner_quaternion(attitude, position_camera)
    rayon_body = tourner_quaternion(conjuguer(attitude), cible_enu - camera_enu)
    if rayon_body.z >= -1e-6:
        return None
    axe_bas_enu = tourner_quaternion(attitude, Vecteur(0.0, 0.0, -1.0))
    if axe_bas_enu.z >= -1e-6:
        return None
    hauteur_verticale = camera_enu.z - cible_enu.z
    distance_telemetre = hauteur_verticale / -axe_bas_enu.z
    return position_camera + rayon_body * (distance_telemetre / -rayon_body.z)


def dans_le_champ(rayon_flu, demi_champ_largeur_deg, demi_champ_hauteur_deg, rotation_image_deg=0.0):
    """Vrai si le rayon (base_link, depuis la caméra) tombe dans l'image rectangulaire.

    La largeur de l'image est l'axe gauche-droite quand `rotation_image_deg` vaut 0.
    """
    if rayon_flu.z >= 0.0:
        return False
    avant, droite = rayon_flu.x, -rayon_flu.y
    psi = math.radians(rotation_image_deg)
    avant_image = avant * math.cos(psi) + droite * math.sin(psi)
    droite_image = -avant * math.sin(psi) + droite * math.cos(psi)
    bas = -rayon_flu.z
    return (abs(droite_image) / bas <= math.tan(math.radians(demi_champ_largeur_deg))
            and abs(avant_image) / bas <= math.tan(math.radians(demi_champ_hauteur_deg)))
