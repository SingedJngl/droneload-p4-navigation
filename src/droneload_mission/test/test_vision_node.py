"""Tests de NoeudVision et de NoeudVisionSimulee hors ROS et sans OpenCV : publieurs
/vision/cible_<id> créés au démarrage, jamais depuis le fil de capture ; signe de vie sur
/vision/etat."""

import importlib
import sys
import threading
import types
from types import SimpleNamespace

import droneload_mission
from droneload_mission.geometrie import Vecteur


class _Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, nom):
        if nom.startswith("__"):
            raise AttributeError(nom)
        enfant = _Msg()
        setattr(self, nom, enfant)
        return enfant


class _FauxPublieur:
    def __init__(self, topic):
        self.topic, self.messages = topic, []

    def publish(self, msg):
        self.messages.append(msg)

    def get_subscription_count(self):
        return 0


class _FauxNode:
    surcharges = {}

    def __init__(self, name):
        self._name = name
        self.publieurs = {}
        self.creations = []                # (topic, fil appelant)
        self._logger = SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None,
                                       error=lambda *a, **k: None)

    def declare_parameter(self, nom, defaut, *_args):
        return SimpleNamespace(value=self.surcharges.get(nom, defaut))

    def create_publisher(self, _type, topic, *_args):
        self.creations.append((topic, threading.get_ident()))
        self.publieurs[topic] = _FauxPublieur(topic)
        return self.publieurs[topic]

    def create_subscription(self, *_args, **_kwargs):
        return None

    def create_timer(self, *_args, **_kwargs):
        return None

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0))

    def get_logger(self):
        return self._logger


class _FauxDetecteur:
    detections = []

    def __init__(self, intrinseques, dictionnaire, ids_acceptes, taille):
        self.ids_acceptes = set(ids_acceptes)

    def detecter(self, _image):
        return list(self.detections)


def _charger_vision_node(monkeypatch, nom="vision_node"):
    """Importe vision_node (ou vision_simulee_node) avec des modules factices. monkeypatch les
    garde jusqu'à la fin du test : le constructeur importe cv_bridge, après l'import du module."""
    def module(nom, **attributs):
        mod = types.ModuleType(nom)
        for cle, valeur in attributs.items():
            setattr(mod, cle, valeur)
        monkeypatch.setitem(sys.modules, nom, mod)

    module("rclpy", init=lambda: None, ok=lambda: True, spin=lambda _n: None,
           shutdown=lambda: None)
    module("rclpy.duration", Duration=lambda **kw: SimpleNamespace(**kw))
    module("rclpy.executors", ExternalShutdownException=type("ExternalShutdownException",
                                                             (Exception,), {}))
    module("rclpy.logging", get_logger=lambda _n: SimpleNamespace(fatal=lambda *_a: None))
    module("rclpy.node", Node=_FauxNode)
    module("rclpy.qos", qos_profile_sensor_data="SENSOR_DATA")
    module("rclpy.time", Time=SimpleNamespace(from_msg=lambda s: s))
    module("geometry_msgs")
    module("geometry_msgs.msg", PointStamped=type("PointStamped", (_Msg,), {}),
           PoseStamped=type("PoseStamped", (_Msg,), {}))
    module("sensor_msgs")
    module("sensor_msgs.msg", CompressedImage=type("CompressedImage", (_Msg,), {}),
           Image=type("Image", (_Msg,), {}), Range=type("Range", (_Msg,), {}))
    module("std_msgs")
    module("std_msgs.msg", String=type("String", (_Msg,), {}))
    module("cv_bridge", CvBridge=lambda: SimpleNamespace())
    module("droneload_mission.detection", DetecteurAruco=_FauxDetecteur,
           Intrinseques=SimpleNamespace(depuis_champ=lambda *_a: "sténopé"),
           annoter=lambda *_a: None)
    # Import neuf, puis retrait du module factice à la fin du test (sys.modules et attribut du
    # paquet) : un autre test ne doit pas le récupérer.
    monkeypatch.delitem(sys.modules, f"droneload_mission.{nom}", raising=False)
    monkeypatch.setattr(droneload_mission, nom, None, raising=False)
    return importlib.import_module(f"droneload_mission.{nom}")


def test_publieurs_crees_au_demarrage_pas_dans_le_fil_de_capture(monkeypatch):
    module = _charger_vision_node(monkeypatch)
    monkeypatch.setattr(_FauxNode, "surcharges", {"source": "ros", "ids_acceptes": [0, 1]})
    monkeypatch.setattr(_FauxDetecteur, "detections", [])
    noeud = module.NoeudVision()
    fil_principal = threading.get_ident()
    assert {"/vision/cible_0", "/vision/cible_1"} <= set(noeud.publieurs)
    assert all(fil == fil_principal for _, fil in noeud.creations)
    nb_creations = len(noeud.creations)

    # traiter() depuis un autre fil, comme _boucle_capture : aucune création de publieur.
    monkeypatch.setattr(_FauxDetecteur, "detections",
                        [SimpleNamespace(identifiant=1, centre_norm=(0.1, -0.2), hauteur_pnp=1.2)])
    stamp = SimpleNamespace(to_msg=lambda: SimpleNamespace(sec=1, nanosec=0))
    erreurs = []

    def capture():
        try:
            noeud.traiter("image", stamp)
        except Exception as e:  # noqa: BLE001
            erreurs.append(e)
    fil = threading.Thread(target=capture)
    fil.start()
    fil.join()
    assert erreurs == []
    assert len(noeud.creations) == nb_creations
    assert len(noeud.publieurs["/vision/cible_1"].messages) == 1
    assert noeud.publieurs["/vision/cible_0"].messages == []
    assert len(noeud.publieurs["/vision/cible"].messages) == 1
    msg = noeud.publieurs["/vision/cible_1"].messages[0]
    assert msg.header.frame_id == "base_link" and msg.point.z < 0
    assert isinstance(noeud.position_camera, Vecteur)


# ------------------------------------- vision simulée : signe de vie (contrat v5)

def test_vision_simulee_publie_son_etat_meme_sans_pose(monkeypatch):
    """Sans GPS, la pose n'arrive qu'après /mission/demarrer, qui exige /vision/etat."""
    module = _charger_vision_node(monkeypatch, "vision_simulee_node")
    monkeypatch.setattr(_FauxNode, "surcharges", {"cibles": [0.0, 0.5, 0.0], "bruit_m": 0.0})
    noeud = module.NoeudVisionSimulee()
    etats = noeud.publieurs["/vision/etat"].messages
    noeud._publier()
    assert [e.data for e in etats] == ["aucun ArUco vu"]
    assert noeud.publieurs["/vision/cible_0"].messages == []

    def pose(z):
        return SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
            pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=z),
                                 orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
    noeud._sur_pose(pose(0.0))                         # au sol : l'ArUco est placé, trop près
    noeud._publier()
    noeud._sur_pose(pose(1.5))
    noeud._publier()
    assert [e.data for e in etats] == ["aucun ArUco vu", "aucun ArUco vu", "ArUco 0 vu"]
    assert len(noeud.publieurs["/vision/cible_0"].messages) == 1
    assert len(noeud.publieurs["/vision/cible"].messages) == 1
