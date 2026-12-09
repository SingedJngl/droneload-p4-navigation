"""Détection ArUco et passage pixel → coordonnées normalisées, sans ROS.

Compatible OpenCV 4.6 (paquet apt d'Ubuntu 24.04) et OpenCV ≥ 4.7, dont l'API ArUco a changé.
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .calibration_camera import normaliser as normaliser_calibre


@dataclass
class Intrinseques:
    largeur: int
    hauteur: int
    K: np.ndarray                    # matrice 3 × 3
    D: np.ndarray                    # coefficients de distorsion
    modele: str = "plumb_bob"        # "plumb_bob" (OpenCV standard) ou "equidistant" (fisheye)
    calibree: bool = False

    @staticmethod
    def depuis_champ(largeur, hauteur, champ_horizontal_deg):
        """Sténopé sans distorsion, déduit du champ horizontal. Valable pour la simulation.
        Sur le grand angle réel, utiliser la calibration au damier (P3-04)."""
        f = (largeur / 2) / math.tan(math.radians(champ_horizontal_deg) / 2)
        K = np.array([[f, 0, largeur / 2], [0, f, hauteur / 2], [0, 0, 1]], dtype=np.float64)
        return Intrinseques(largeur, hauteur, K, np.zeros(5), "plumb_bob", False)

    @staticmethod
    def depuis_yaml(donnees):
        """Fichier au format camera_info de ROS (camera_calibration, ou export OpenCV recopié)."""
        K = np.array(donnees["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
        D = np.array(donnees["distortion_coefficients"]["data"], dtype=np.float64).ravel()
        modele = donnees.get("distortion_model", "plumb_bob")
        if modele not in ("plumb_bob", "rational_polynomial", "equidistant"):
            raise ValueError(f"modèle de distorsion non géré : {modele}")
        return Intrinseques(int(donnees["image_width"]), int(donnees["image_height"]),
                            K, D, modele, True)

    def mettre_a_l_echelle(self, largeur, hauteur):
        """La calibration est faite à une résolution ; le traitement peut en utiliser une autre
        de même format. Focales et centre suivent l'échelle, la distorsion ne change pas."""
        if (largeur, hauteur) == (self.largeur, self.hauteur):
            return self
        sx, sy = largeur / self.largeur, hauteur / self.hauteur
        if abs(sx - sy) > 1e-3:
            raise ValueError("le format de l'image diffère de celui de la calibration")
        K = self.K.copy()
        K[0, :] *= sx
        K[1, :] *= sy
        return Intrinseques(largeur, hauteur, K, self.D, self.modele, self.calibree)

    def normaliser(self, points_px):
        """Pixels (N × 2) → coordonnées normalisées corrigées de la distorsion (N × 2)."""
        if not self.calibree:
            pts = np.asarray(points_px, dtype=np.float64).reshape(-1, 2)
            return (pts - self.K[:2, 2]) / np.diag(self.K)[:2]
        # Itérations poussées : les 5 d'OpenCV par défaut ne suffisent pas au bord du grand angle.
        return normaliser_calibre(points_px, self.K, self.D, self.modele)


@dataclass
class Detection:
    identifiant: int
    coins_px: np.ndarray             # 4 × 2, ordre ArUco (haut-gauche, haut-droit, bas-droit, bas-gauche)
    centre_norm: Tuple[float, float]
    hauteur_pnp: Optional[float]     # distance caméra → marqueur le long de l'axe optique, si connue


def _dictionnaire(nom):
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, nom))


class DetecteurAruco:
    def __init__(self, intrinseques: Intrinseques, dictionnaire="DICT_4X4_50",
                 ids_acceptes: Sequence[int] = (0,), taille_marqueur: float = 0.20):
        self.intr = intrinseques
        self.ids_acceptes = set(int(i) for i in ids_acceptes)
        self.taille = taille_marqueur
        dico = _dictionnaire(dictionnaire)
        if hasattr(cv2.aruco, "ArucoDetector"):          # OpenCV ≥ 4.7
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            detecteur = cv2.aruco.ArucoDetector(dico, params)
            self._detecter = lambda img: detecteur.detectMarkers(img)
        else:                                             # OpenCV 4.6
            params = cv2.aruco.DetectorParameters_create()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detecter = lambda img: cv2.aruco.detectMarkers(img, dico, parameters=params)
        s = taille_marqueur / 2
        self._modele_3d = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]],
                                   dtype=np.float64)

    def detecter(self, image) -> List[Detection]:
        gris = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        coins, ids, _ = self._detecter(gris)
        resultats = []
        if ids is None:
            return resultats
        for c, i in zip(coins, ids.ravel()):
            # Filtrer les ids attendus : la simulation a déjà montré de fausses détections
            # (ids 17 et 37, absents du terrain, sitl/README.md).
            if int(i) not in self.ids_acceptes:
                continue
            c = c.reshape(4, 2).astype(np.float64)
            norm = self.intr.normaliser(c)
            centre = self._centre(norm)
            resultats.append(Detection(int(i), c, centre, self._hauteur_pnp(norm)))
        return resultats

    @staticmethod
    def _centre(n):
        """Intersection des diagonales, en coordonnées normalisées : c'est l'image exacte du
        centre du marqueur, même vu en perspective (la moyenne des coins ne l'est pas)."""
        p1, p3, p2, p4 = n[0], n[2], n[1], n[3]
        d1, d2 = p3 - p1, p4 - p2
        det = d1[0] * (-d2[1]) - d1[1] * (-d2[0])
        if abs(det) < 1e-12:
            m = n.mean(axis=0)
            return float(m[0]), float(m[1])
        b = p2 - p1
        t = (b[0] * (-d2[1]) - b[1] * (-d2[0])) / det
        c = p1 + t * d1
        return float(c[0]), float(c[1])

    def _hauteur_pnp(self, norm):
        """Profondeur du marqueur par sa taille apparente. Secours si le télémètre manque."""
        if self.taille <= 0:
            return None
        ok, _, tvec = cv2.solvePnP(self._modele_3d, norm.reshape(-1, 1, 2), np.eye(3), None,
                                   flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok or tvec[2, 0] <= 0:
            return None
        return float(tvec[2, 0])


def annoter(image, detections: List[Detection], texte: str):
    """Image annotée pour l'affichage imposé par le règlement (flux annoté et texte)."""
    sortie = image if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    sortie = sortie.copy()
    for d in detections:
        pts = d.coins_px.astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(sortie, [pts], True, (0, 255, 0), 2)
        c = d.coins_px.mean(axis=0).astype(int)
        cv2.putText(sortie, f"ArUco {d.identifiant}", (int(c[0]) + 8, int(c[1]) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    h, w = sortie.shape[:2]
    cv2.line(sortie, (w // 2 - 15, h // 2), (w // 2 + 15, h // 2), (0, 0, 255), 1)
    cv2.line(sortie, (w // 2, h // 2 - 15), (w // 2, h // 2 + 15), (0, 0, 255), 1)
    cv2.putText(sortie, texte, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    return sortie
