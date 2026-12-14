"""Test de launch/sitl.launch.py hors ROS : même position de caméra pour /vision et /mission."""

import importlib.util
import sys
import types
from pathlib import Path
from types import SimpleNamespace

PAQUET = Path(__file__).resolve().parent.parent
MISSION_YAML = PAQUET / "config" / "mission.yaml"


def _charger_launch():
    bouchons = {}

    def module(nom, **attributs):
        mod = types.ModuleType(nom)
        for cle, valeur in attributs.items():
            setattr(mod, cle, valeur)
        bouchons[nom] = mod

    class LaunchConfiguration:
        def __init__(self, nom):
            self.nom = nom

        def perform(self, contexte):
            return contexte[self.nom]

    module("ament_index_python")
    module("ament_index_python.packages", get_package_share_directory=lambda _p: str(PAQUET))
    module("launch", LaunchDescription=list)
    module("launch.actions", DeclareLaunchArgument=lambda *a, **k: None,
           OpaqueFunction=lambda **k: None)
    module("launch.substitutions", LaunchConfiguration=LaunchConfiguration)
    module("launch_ros")
    module("launch_ros.actions", Node=lambda **k: SimpleNamespace(**k))
    sauvegarde = {k: sys.modules.get(k) for k in bouchons}
    sys.modules.update(bouchons)
    try:
        spec = importlib.util.spec_from_file_location("sitl_launch",
                                                      PAQUET / "launch" / "sitl.launch.py")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    finally:
        for k, ancien in sauvegarde.items():
            if ancien is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = ancien


def _contexte(vision):
    return {"vision": vision, "mission": "1", "methode_pose": "A", "demarrage_auto": "false",
            "bruit_m": "0.03", "cibles": ""}


def _parametres(noeuds, nom):
    return next(n for n in noeuds if n.name == nom).parameters[0]


def test_gazebo_meme_position_camera_pour_vision_et_mission():
    launch = _charger_launch()
    noeuds = launch._noeuds_mission(_contexte("gazebo"), str(MISSION_YAML))
    vision, mission = _parametres(noeuds, "vision"), _parametres(noeuds, "mission")
    assert vision["position_camera"] == mission["position_camera"] == [0.10, 0.0, -0.07]
    assert mission["mission"] == 1 and mission["methode_pose"] == "A"


def test_vision_simulee_garde_la_position_de_mission_yaml():
    launch = _charger_launch()
    noeuds = launch._noeuds_mission(_contexte("simulee"), str(MISSION_YAML))
    vision, mission = _parametres(noeuds, "vision"), _parametres(noeuds, "mission")
    assert vision["position_camera"] == mission["position_camera"] == [0.13, 0.0, -0.07]
