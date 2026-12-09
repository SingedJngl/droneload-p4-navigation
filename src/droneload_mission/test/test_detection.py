"""Détection sur des images synthétiques : un ArUco 20 cm posé au sol, vu par une caméra
sténopé à une hauteur et un décalage connus. Vérifie l'écart en mètres et la hauteur PnP."""

import math

import cv2
import numpy as np
import pytest

from droneload_mission.detection import DetecteurAruco, Intrinseques
from droneload_mission.geometrie import ecart_flu

L, H = 1536, 864


def image_du_sol(intr, cible_avant, cible_droite, hauteur, taille=0.20, ident=0, lacet_deg=0.0):
    """Rend le marqueur vu d'en haut. Caméra verticale, haut de l'image vers l'avant."""
    dico = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    cote = 400
    marqueur = (cv2.aruco.generateImageMarker(dico, ident, cote) if hasattr(cv2.aruco, "generateImageMarker")
                else cv2.aruco.drawMarker(dico, ident, cote))
    marge = 80                                          # bord blanc autour du marqueur
    tuile = cv2.copyMakeBorder(marqueur, marge, marge, marge, marge, cv2.BORDER_CONSTANT, value=255)
    n = tuile.shape[0]
    echelle = taille / cote                              # m par pixel de la tuile
    a = math.radians(lacet_deg)
    coins_tuile = np.array([[0, 0], [n, 0], [n, n], [0, n]], dtype=np.float32)
    projetes = []
    for u, v in coins_tuile:
        # Coordonnées au sol du coin (avant, droite), marqueur centré en (cible_avant, cible_droite).
        du, dv = (u - n / 2) * echelle, (v - n / 2) * echelle
        droite = cible_droite + du * math.cos(a) - dv * math.sin(a)
        avant = cible_avant - (du * math.sin(a) + dv * math.cos(a))
        xn, yn = droite / hauteur, -avant / hauteur       # caméra verticale
        projetes.append([intr.K[0, 0] * xn + intr.K[0, 2], intr.K[1, 1] * yn + intr.K[1, 2]])
    M = cv2.getPerspectiveTransform(coins_tuile, np.array(projetes, dtype=np.float32))
    img = np.full((H, L), 140, np.uint8)               # sol gris
    rendu = cv2.warpPerspective(tuile, M, (L, H), flags=cv2.INTER_LINEAR, borderValue=0)
    masque = cv2.warpPerspective(np.full_like(tuile, 255), M, (L, H)) > 0
    img[masque] = rendu[masque]
    return img


@pytest.fixture
def intr():
    return Intrinseques.depuis_champ(L, H, 102.0)


@pytest.mark.parametrize("avant,droite,hauteur,lacet", [
    (0.0, 0.0, 1.2, 0), (0.30, -0.10, 1.2, 15), (-0.25, 0.40, 1.5, 40), (0.05, 0.05, 0.6, 0)])
def test_ecart_et_hauteur(intr, avant, droite, hauteur, lacet):
    det = DetecteurAruco(intr, ids_acceptes=[0])
    img = image_du_sol(intr, avant, droite, hauteur, lacet_deg=lacet)
    d = det.detecter(img)
    assert len(d) == 1
    v = ecart_flu(*d[0].centre_norm, hauteur)
    assert abs(v.x - avant) < 0.01 and abs(-v.y - droite) < 0.01      # au cm près
    assert abs(d[0].hauteur_pnp - hauteur) < 0.03 * hauteur


def test_ids_non_attendus_ignores(intr):
    det = DetecteurAruco(intr, ids_acceptes=[0])
    assert det.detecter(image_du_sol(intr, 0.1, 0.1, 1.2, ident=7)) == []


def test_distorsion_corrigee():
    """Avec un modèle de distorsion, les pixels sont corrigés avant le calcul de l'écart."""
    f = 700.0
    K = np.array([[f, 0, L / 2], [0, f, H / 2], [0, 0, 1]])
    D = np.array([-0.25, 0.07, 0.0, 0.0, 0.0])
    intr = Intrinseques(L, H, K, D, "plumb_bob", True)
    # Un point dont on connaît la position normalisée vraie, distordu par OpenCV.
    vrai = np.array([[[0.35, -0.2]]])
    px, _ = cv2.projectPoints(np.array([[0.35, -0.2, 1.0]]), np.zeros(3), np.zeros(3), K, D)
    retrouve = intr.normaliser(px.reshape(1, 2))
    assert np.allclose(retrouve, vrai.reshape(1, 2), atol=1e-4)


def test_mise_a_l_echelle():
    intr = Intrinseques.depuis_champ(4608, 2592, 102.0)
    petite = intr.mettre_a_l_echelle(1536, 864)
    assert np.isclose(petite.K[0, 0], intr.K[0, 0] / 3) and np.isclose(petite.K[1, 2], 432)
