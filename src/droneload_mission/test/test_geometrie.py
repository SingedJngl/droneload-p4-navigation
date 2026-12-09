import math

import pytest

from droneload_mission.geometrie import (Vecteur, angles_landing_target, ecart_flu,
                                         ecart_horizontal_enu, mesure_simulee,
                                         rayon_camera_vers_flu, tourner_quaternion)


def quat_rpy(roulis, tangage, lacet):
    """Quaternion (x, y, z, w) d'une attitude ENU/FLU, convention ZYX."""
    cr, sr = math.cos(roulis / 2), math.sin(roulis / 2)
    cp, sp = math.cos(tangage / 2), math.sin(tangage / 2)
    cy, sy = math.cos(lacet / 2), math.sin(lacet / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def proche(a, b, tol=1e-6):
    return abs(a - b) < tol


def test_haut_de_l_image_devant():
    r = rayon_camera_vers_flu(0.0, -0.5)          # point au-dessus du centre de l'image
    assert proche(r.x, 0.5) and proche(r.y, 0.0) and r.z == -1.0


def test_droite_de_l_image_a_droite():
    r = rayon_camera_vers_flu(0.5, 0.0)
    assert proche(r.x, 0.0) and proche(r.y, -0.5)  # y FLU négatif = à droite


def test_rotation_image_90():
    # Haut de l'image vers la droite du drone.
    r = rayon_camera_vers_flu(0.0, -0.5, rotation_image_deg=90)
    assert proche(r.x, 0.0) and proche(r.y, -0.5)


def test_exemple_de_l_architecture():
    # 50 px à 2 m avec une focale de 1000 px donnent 10 cm (memoire projet §5.4).
    v = ecart_flu(50 / 1000, 0.0, 2.0)
    assert proche(v.y, -0.10) and proche(v.z, -2.0)


def test_angles_reconstruits_comme_ardupilot():
    v = Vecteur(0.3, -0.2, -1.5)                  # devant, à droite, en dessous
    ax, ay = angles_landing_target(v)
    # Formule d'AC_PrecLand_MAVLink.cpp : (-tan(angle_y), tan(angle_x), 1) en FRD.
    los = (-math.tan(ay), math.tan(ax), 1.0)
    frd = (v.x / -v.z, -v.y / -v.z, 1.0)
    assert all(proche(a, b) for a, b in zip(los, frd))


def test_rotation_quaternion_lacet_90():
    q = quat_rpy(0, 0, math.pi / 2)
    v = tourner_quaternion(q, Vecteur(1, 0, 0))
    assert proche(v.x, 0) and proche(v.y, 1)


@pytest.mark.parametrize("roulis,tangage,lacet", [
    (0, 0, 0), (0.1, 0, 0), (0, -0.15, 0.7), (0.12, 0.08, -2.0), (-0.2, 0.17, 3.0)])
def test_aller_retour_simulation_correction(roulis, tangage, lacet):
    """La correction d'attitude de /mission retrouve l'écart réel, quelle que soit l'attitude."""
    q = quat_rpy(roulis, tangage, lacet)
    cam = Vecteur(0.10, 0.0, -0.07)
    drone = Vecteur(2.0, 1.0, 1.3)
    cible = Vecteur(2.25, 0.85, 0.0)
    v = mesure_simulee(cible, drone, q, cam)
    ex, ey = ecart_horizontal_enu(v, q, cam)
    assert proche(ex, cible.x - drone.x, 1e-9) and proche(ey, cible.y - drone.y, 1e-9)


def test_sans_correction_l_inclinaison_fausse_l_ecart():
    """5° de tangage à 1,5 m décalent le point visé d'environ 13 cm (Objectifs P3-06)."""
    q = quat_rpy(0, math.radians(5), 0)
    drone, cible = Vecteur(0, 0, 1.5), Vecteur(0, 0, 0)
    v = mesure_simulee(cible, drone, q)
    assert proche(abs(v.x), 1.5 * math.tan(math.radians(5)), 0.01)   # 13 cm de faux écart
    ex, ey = ecart_horizontal_enu(v, q)
    assert proche(ex, 0, 1e-9) and proche(ey, 0, 1e-9)


def test_champ_rectangulaire_a_1m5():
    """À 1,5 m, l'image couvre ±1,85 m sur les côtés mais ±0,99 m devant et derrière."""
    from droneload_mission.geometrie import dans_le_champ
    assert dans_le_champ(Vecteur(0.0, -1.8, -1.5), 51, 33.5)        # 1,8 m à droite : vu
    assert dans_le_champ(Vecteur(0.95, 0.0, -1.5), 51, 33.5)        # 0,95 m devant : vu
    assert not dans_le_champ(Vecteur(1.2, 0.0, -1.5), 51, 33.5)     # 1,2 m devant : hors champ
    assert dans_le_champ(Vecteur(1.2, 0.0, -1.5), 51, 33.5, rotation_image_deg=90)
