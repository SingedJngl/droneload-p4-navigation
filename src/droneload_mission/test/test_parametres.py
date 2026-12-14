from pathlib import Path

from droneload_mission.parametres import charger_parametres

MISSION_YAML = Path(__file__).resolve().parent.parent / "config" / "mission.yaml"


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
