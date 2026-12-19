import importlib.util
import re
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from droneload_mission.geometrie import Vecteur
from droneload_mission.parametres import charger_parametres, reglages_depuis_dict

PAQUET = Path(__file__).resolve().parent.parent
DEPOT = PAQUET.parent.parent
MISSION_YAML = PAQUET / "config" / "mission.yaml"
TERRAIN_YAML = DEPOT / "sitl" / "gazebo" / "terrain.yaml"


def _charger_script(nom, chemin):
    spec = importlib.util.spec_from_file_location(nom, chemin)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_charger_parametres_vision_applique_surcharges():
    p = charger_parametres(MISSION_YAML, "vision", {
        "source": "ros",
        "fichier_calibration": "/tmp/calib.yaml",
    })
    assert p["position_camera"] == [0.13, 0.0, -0.07]
    assert p["topic_telemetre"] == "/mavros/rangefinder_pub"
    assert p["rotation_image_deg"] == 90.0
    assert p["taille_marqueur"] == 0.228
    assert p["source"] == "ros"
    assert p["fichier_calibration"] == "/tmp/calib.yaml"


def test_charger_parametres_mission_applique_surcharges():
    p = charger_parametres(MISSION_YAML, "mission", {
        "mission": 4,
        "methode_pose": "B",
    })
    assert p["position_camera"] == [0.13, 0.0, -0.07]
    assert p["topic_telemetre"] == "/mavros/rangefinder_pub"
    assert p["gain_xy"] == 0.5
    assert p["vitesse_xy_max"] == 0.20
    assert p["mission"] == 4
    assert p["methode_pose"] == "B"


def test_mission_yaml_seuil_batterie_laisse_a_ardupilot():
    """Décision du 14/12 : 0 désactive le seuil de /mission, le failsafe d'ArduPilot fait le posé."""
    p = charger_parametres(MISSION_YAML, "mission")
    assert p["tension_atterrissage"] == 0.0
    assert p["duree_mission_max"] == 240.0            # les autres seuils ne bougent pas
    assert p["duree_recherche_max"] == 40.0


def test_reglages_depuis_dict_reprend_gains_et_camera_de_mission_yaml():
    r = reglages_depuis_dict(charger_parametres(MISSION_YAML, "mission"))
    assert r.position_camera == Vecteur(0.13, 0.0, -0.07)
    assert r.gain_xy == 0.5
    assert r.vitesse_xy_max == 0.20
    assert r.tension_atterrissage == 0.0


def test_banc_sitl_charge_mission_yaml_et_champ_tourne_a_90():
    banc_mod = _charger_script("banc_sitl", DEPOT / "sitl" / "banc_sitl.py")
    reglages, dl, dh, rot = banc_mod.charger_configuration_banc(MISSION_YAML)
    assert reglages.position_camera == Vecteur(0.13, 0.0, -0.07)
    assert reglages.gain_xy == 0.5 and reglages.vitesse_xy_max == 0.20
    assert (dl, dh, rot) == (51.0, 33.5, 90.0)

    # À +90°, le grand côté (102°, ±1,85 m à 1,5 m) est devant-derrière et le petit côté
    # (67°, ±0,99 m) est gauche-droite : un ArUco à 1,4 m devant est vu, à 1,4 m à gauche non.
    b = banc_mod.Banc.__new__(banc_mod.Banc)
    b.a = SimpleNamespace(cam=reglages.position_camera, demi_largeur=dl, demi_hauteur=dh,
                          rotation_image=rot, perte=0.0, bruit=0.0, latence=0.1)
    b.t, b.vrai, b.h = 1.0, (0.0, 0.0), 1.5
    b.att_vraie = b.att = (0.0, 0.0, 0.0, 1.0)       # cap Est (+x = avant, +y = gauche)
    b.mesures, b.id_suivi = [], None
    b.vision({0: Vecteur(1.4, 0.0, 0.0), 1: Vecteur(0.0, 1.4, 0.0)})
    ids_vus = [ident for _, ident, _ in b.mesures]
    assert ids_vus == [0]


def test_fenetre_gazebo_place_les_aruco_verso_a_gauche_ou_a_droite_jamais_au_centre(tmp_path):
    gm = _charger_script("generer_monde", DEPOT / "sitl" / "gazebo" / "generer_monde.py")
    cfg = yaml.safe_load(TERRAIN_YAML.read_text(encoding="utf-8"))
    textures = {i: f"aruco_{i}.png" for i in range(10)}
    plaque = 0.20 * (8 / 6)

    def pose_y(sdf, nom):
        m_pose = re.search(rf'<visual name="{nom}"><pose>([^<]+)</pose>', sdf)
        assert m_pose is not None, nom
        return float(m_pose.group(1).split()[1])

    gauche = gm.modele_fenetre(cfg, 1.50, plaque, textures, cote_verso="gauche")
    droite = gm.modele_fenetre(cfg, 1.50, plaque, textures, cote_verso="droite")
    y8_g, y9_g = pose_y(gauche, "aruco_8"), pose_y(gauche, "aruco_9")
    y8_d, y9_d = pose_y(droite, "aruco_8"), pose_y(droite, "aruco_9")
    assert y8_g == pytest.approx(y9_g) and y8_g > 0.2
    assert y8_d == pytest.approx(y9_d) and y8_d == pytest.approx(-y8_g)

    with pytest.raises(ValueError, match="centre"):
        gm.modele_fenetre(cfg, 1.50, plaque, textures, cote_verso="centre")

    sdf_genere = gm.generer(cfg, tmp_path, 1.35, cote_verso="droite")
    assert sdf_genere.exists()
    assert pose_y(sdf_genere.read_text(encoding="utf-8"), "aruco_8") == pytest.approx(y8_d)

