"""Tests de NoeudVision et de NoeudVisionSimulee hors ROS et sans OpenCV : publieurs
/vision/cible_<id> créés au démarrage, jamais depuis le fil de capture ; signe de vie et pannes
sur /vision/etat."""

import importlib
import sys
import threading
import time
import types
from types import SimpleNamespace

import pytest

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


class _FauxTemps:
    """Instant ROS factice : se soustrait et se convertit en message."""
    nanoseconds = 0

    def __sub__(self, _autre):
        return self

    def to_msg(self):
        return SimpleNamespace(sec=0, nanosec=0)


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
        return SimpleNamespace(now=_FauxTemps)

    def get_logger(self):
        return self._logger

    def destroy_node(self):
        return None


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
           Intrinseques=SimpleNamespace(
               depuis_champ=lambda *_a: "sténopé",
               depuis_yaml=lambda _d: SimpleNamespace(
                   mettre_a_l_echelle=lambda *_t: SimpleNamespace(modele="test", K={(0, 0): 1.0}))),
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


# ------------------- caméra figée, image en erreur (contrat v5, « pannes »)

class _FausseCamera:
    """Picamera2 factice. `nb_images` images, puis capture_request() ne rend plus la main,
    comme la vraie quand le capteur se fige : elle attend sans limite de temps."""
    nb_images = 10 ** 9
    camera_controls = {}

    def __init__(self):
        self.rendues = 0

    def create_video_configuration(self, **_kw):
        return {}

    def configure(self, _config):
        pass

    def start(self):
        pass

    def close(self):
        pass

    def capture_request(self):
        if self.rendues >= self.nb_images:
            threading.Event().wait()
        self.rendues += 1
        time.sleep(0.002)
        return SimpleNamespace(make_array=lambda _flux: f"image {self.rendues}",
                               get_metadata=lambda: {}, release=lambda: None)


class _FausseWebcam:
    """cv2.VideoCapture factice, figée après le même nombre d'images."""

    def __init__(self, _indice):
        self.rendues = 0

    def isOpened(self):
        return True

    def set(self, *_a):
        pass

    def release(self):
        pass

    def read(self):
        if self.rendues >= _FausseCamera.nb_images:
            threading.Event().wait()
        self.rendues += 1
        time.sleep(0.002)
        return True, SimpleNamespace(shape=(864, 1536, 3))


def _attendre(condition, delai=5.0):
    limite = time.monotonic() + delai
    while not condition():
        assert time.monotonic() < limite, "rien au bout du délai"
        time.sleep(0.002)


@pytest.fixture
def vision_pi(monkeypatch, tmp_path):
    """Fabrique : module vision_node et caméra factices, délais raccourcis pour le test."""
    def fabrique(nb_images=10 ** 9, detecter=lambda _image: [], delai=0.5, delai_debut=2.0,
                 source="picamera2"):
        module = _charger_vision_node(monkeypatch)
        monkeypatch.setitem(sys.modules, "picamera2", SimpleNamespace(Picamera2=_FausseCamera))
        monkeypatch.setitem(sys.modules, "cv2", SimpleNamespace(
            VideoCapture=_FausseWebcam, CAP_PROP_FRAME_WIDTH=3, CAP_PROP_FRAME_HEIGHT=4))
        calibration = tmp_path / "calibration.yaml"
        calibration.write_text("{}", encoding="utf-8")
        monkeypatch.setattr(_FauxNode, "surcharges",
                            {"fichier_calibration": str(calibration), "source": source})
        monkeypatch.setattr(_FausseCamera, "nb_images", nb_images)
        monkeypatch.setattr(_FauxDetecteur, "detecter", lambda _self, image: detecter(image))
        monkeypatch.setattr(module, "DELAI_IMAGE", delai)
        monkeypatch.setattr(module, "DELAI_PREMIERE_IMAGE", delai_debut)
        return module
    return fabrique


def _textes(noeud):
    return [msg.data for msg in noeud.publieurs["/vision/etat"].messages]


@pytest.mark.parametrize("source", ["picamera2", "v4l2"])
def test_camera_figee_annoncee_puis_arret(vision_pi, source):
    module = vision_pi(nb_images=5, source=source)
    noeud = module.NoeudVision()
    _attendre(lambda: len(_textes(noeud)) == 5)
    noeud._surveiller()                                # dernière image toute récente : rien
    time.sleep(module.DELAI_IMAGE + 0.05)
    with pytest.raises(module.ErreurVision):
        noeud._surveiller()
    assert _textes(noeud)[:5] == ["aucun ArUco vu"] * 5
    assert _textes(noeud)[-1].startswith("ERREUR caméra : aucune image depuis")
    noeud.destroy_node()


def test_camera_muette_au_demarrage_delai_plus_long(vision_pi):
    module = vision_pi(nb_images=0, delai=0.05, delai_debut=1.0)
    noeud = module.NoeudVision()
    time.sleep(0.2)
    noeud._surveiller()                                # ouverture de la caméra : on patiente
    assert _textes(noeud) == []
    time.sleep(0.9)
    with pytest.raises(module.ErreurVision):
        noeud._surveiller()
    assert _textes(noeud)[-1].startswith("ERREUR caméra")
    noeud.destroy_node()


def test_camera_figee_arrete_le_processus_avec_le_code_1(vision_pi):
    """Le fil de capture reste bloqué dans la caméra : il ne doit pas retenir l'arrêt."""
    module = vision_pi(nb_images=3, delai=0.2)

    def spin(noeud):
        for _ in range(500):
            noeud._surveiller()
            time.sleep(0.01)
    module.rclpy.spin = spin
    with pytest.raises(SystemExit) as fin:
        module.main()
    assert fin.value.code == 1


def test_image_en_erreur_sautee(vision_pi):
    """Une erreur isolée, même répétée, ne coupe pas la vision."""
    def detecter(image):
        if int(image.split()[1]) % 3 == 0:
            raise ValueError("image corrompue")
        return []
    module = vision_pi(detecter=detecter)
    noeud = module.NoeudVision()
    _attendre(lambda: len(_textes(noeud)) >= 60)
    noeud._surveiller()
    assert noeud._fil.is_alive() and noeud.erreur_fatale is None
    assert set(_textes(noeud)) == {"aucun ArUco vu"}
    noeud._arret.set()
    noeud._fil.join(1.0)


def test_erreurs_de_suite_valent_une_panne(vision_pi):
    vues = []

    def detecter(image):
        vues.append(image)
        raise ValueError("détecteur cassé")
    module = vision_pi(detecter=detecter)
    noeud = module.NoeudVision()
    noeud._fil.join(2.0)
    assert not noeud._fil.is_alive() and len(vues) == module.ERREURS_MAX
    assert len(_textes(noeud)) == 1
    assert _textes(noeud)[0].startswith("ERREUR traitement")
    assert "détecteur cassé" in _textes(noeud)[0]
    with pytest.raises(module.ErreurVision):
        noeud._surveiller()
    assert len(_textes(noeud)) == 1                    # annoncée une seule fois


def test_image_ros_en_erreur_sautee_puis_panne(monkeypatch):
    """Même règle avec la caméra de Gazebo, conversion de l'image comprise."""
    module = _charger_vision_node(monkeypatch)
    monkeypatch.setattr(_FauxNode, "surcharges", {"source": "ros"})
    noeud = module.NoeudVision()
    msg = SimpleNamespace(header=SimpleNamespace(stamp=_FauxTemps()))

    def en_erreur(*_a, **_k):
        raise ValueError("encodage inconnu")
    noeud.pont.imgmsg_to_cv2 = en_erreur
    for _ in range(module.ERREURS_MAX - 1):
        noeud._sur_image_ros(msg)
    noeud.pont.imgmsg_to_cv2 = lambda *_a, **_k: "image"
    noeud._sur_image_ros(msg)                          # une bonne image remet le compte à zéro
    assert _textes(noeud) == ["aucun ArUco vu"]
    noeud.pont.imgmsg_to_cv2 = en_erreur
    for _ in range(module.ERREURS_MAX - 1):
        noeud._sur_image_ros(msg)
    with pytest.raises(module.ErreurVision):
        noeud._sur_image_ros(msg)
    assert _textes(noeud)[-1].startswith("ERREUR traitement")
