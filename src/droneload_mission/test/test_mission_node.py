"""Tests unitaires de NoeudMission hors ROS (avec bouchons minimaux pour rclpy/mavros_msgs)."""

import importlib
import math
import sys
import types
from types import SimpleNamespace

import pytest

from droneload_mission import machine as m
from droneload_mission.geometrie import Vecteur


class _FauxClient:
    def __init__(self, nom):
        self.nom = nom
        self.prete = True
        self.appels = []
        self.rappels = []             # add_done_callback des appels, pour simuler la réponse

    def service_is_ready(self):
        return self.prete

    def call_async(self, req):
        self.appels.append(req)
        f = SimpleNamespace(add_done_callback=self.rappels.append, result=lambda: None)
        return f


class _FauxLogger:
    def __init__(self):
        self.infos = []
        self.warnings = []
        self.errors = []

    def info(self, msg):
        self.infos.append(msg)

    def warning(self, msg):
        self.warnings.append(msg)

    def error(self, msg, **_kw):
        self.errors.append(msg)


class _FauxPublieur:
    def __init__(self, topic, qos):
        self.topic, self.qos, self.messages = topic, qos, []

    def publish(self, msg):
        self.messages.append(msg)


class _FauxNode:
    surcharges = {}                   # paramètres imposés au prochain nœud créé

    def __init__(self, name):
        self._name = name
        self._horloge_ns = 0
        self._logger = _FauxLogger()
        self.publieurs = {}
        self.abonnements = []
        self.services = {}

    def declare_parameter(self, nom, defaut, _desc=None):
        return SimpleNamespace(value=self.surcharges.get(nom, defaut))

    def create_subscription(self, _type, topic, *_args, **_kwargs):
        self.abonnements.append(topic)
        return None

    def create_publisher(self, _type, topic, qos, *_args, **_kwargs):
        self.publieurs[topic] = _FauxPublieur(topic, qos)
        return self.publieurs[topic]

    def create_client(self, _srv, nom):
        return _FauxClient(nom)

    def create_service(self, _srv, nom, rappel, *_args, **_kwargs):
        self.services[nom] = rappel
        return None

    def create_timer(self, *_args, **_kwargs):
        return None

    def get_clock(self):
        noeud = self
        return SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=noeud._horloge_ns,
            to_msg=lambda: SimpleNamespace(sec=0, nanosec=0),
        ))

    def get_logger(self):
        return self._logger


class _Msg:
    """Message factice : champs donnés en mots-clés, sous-champs créés à la première écriture
    (msg.header.stamp = …), comme les messages ROS qui naissent avec tous leurs champs."""

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, nom):
        if nom.startswith("__"):
            raise AttributeError(nom)
        enfant = _Msg()
        setattr(self, nom, enfant)
        return enfant


def _charger_mission_node():
    """Importe mission_node avec des modules ROS factices sans polluer sys.modules."""
    def msg_cls(nom):
        # State et String restent stricts : un champ oublié (armed) ne doit pas valoir vrai.
        if nom in ("State", "String", "ParameterDescriptor"):
            return type(nom, (), {"__init__": lambda self, **kw: self.__dict__.update(kw)})
        return type(nom, (_Msg,), {})

    def srv_cls(nom):
        req = type(f"{nom}_Request", (), {"__init__": lambda self, **kw: self.__dict__.update(kw)})
        return type(nom, (), {"Request": req})

    bouchons = {}
    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda: None
    rclpy.ok = lambda: True
    rclpy.spin = lambda _n: None
    rclpy.shutdown = lambda: None
    bouchons["rclpy"] = rclpy

    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = _FauxNode
    bouchons["rclpy.node"] = rclpy_node

    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.DurabilityPolicy = SimpleNamespace(TRANSIENT_LOCAL="TRANSIENT_LOCAL")
    rclpy_qos.ReliabilityPolicy = SimpleNamespace(RELIABLE="RELIABLE")
    rclpy_qos.QoSProfile = lambda **kw: SimpleNamespace(**kw)
    rclpy_qos.qos_profile_sensor_data = "SENSOR_DATA"
    bouchons["rclpy.qos"] = rclpy_qos

    rclpy_time = types.ModuleType("rclpy.time")
    rclpy_time.Time = SimpleNamespace(
        from_msg=lambda s: SimpleNamespace(nanoseconds=int(s.sec * 1e9 + s.nanosec)))
    bouchons["rclpy.time"] = rclpy_time

    rcl_int = types.ModuleType("rcl_interfaces")
    rcl_int_msg = types.ModuleType("rcl_interfaces.msg")
    rcl_int_msg.ParameterDescriptor = msg_cls("ParameterDescriptor")
    bouchons["rcl_interfaces"] = rcl_int
    bouchons["rcl_interfaces.msg"] = rcl_int_msg

    for pkg, msgs in [
        ("geographic_msgs", ["GeoPointStamped"]),
        ("geometry_msgs", ["PointStamped", "PoseStamped", "TwistStamped"]),
        ("sensor_msgs", ["BatteryState", "Range"]),
        ("std_msgs", ["String"]),
    ]:
        p = types.ModuleType(pkg)
        pm = types.ModuleType(f"{pkg}.msg")
        for nom in msgs:
            setattr(pm, nom, msg_cls(nom))
        bouchons[pkg] = p
        bouchons[f"{pkg}.msg"] = pm

    mav_msg = types.ModuleType("mavros_msgs.msg")
    mav_msg.LandingTarget = msg_cls("LandingTarget")
    mav_msg.State = msg_cls("State")
    mav_msg.AttitudeTarget = msg_cls("AttitudeTarget")
    for nom, bit in (("IGNORE_ROLL_RATE", 1), ("IGNORE_PITCH_RATE", 2), ("IGNORE_YAW_RATE", 4)):
        setattr(mav_msg.AttitudeTarget, nom, bit)      # valeurs de AttitudeTarget.msg
    mav_srv = types.ModuleType("mavros_msgs.srv")
    for nom in ["CommandBool", "CommandLong", "CommandTOL", "SetMode", "StreamRate"]:
        setattr(mav_srv, nom, srv_cls(nom))
    bouchons["mavros_msgs"] = types.ModuleType("mavros_msgs")
    bouchons["mavros_msgs.msg"] = mav_msg
    bouchons["mavros_msgs.srv"] = mav_srv

    std_srvs = types.ModuleType("std_srvs")
    std_srvs_srv = types.ModuleType("std_srvs.srv")
    std_srvs_srv.Trigger = srv_cls("Trigger")
    bouchons["std_srvs"] = std_srvs
    bouchons["std_srvs.srv"] = std_srvs_srv

    sauvegarde = {k: sys.modules.get(k) for k in bouchons}
    sys.modules.update(bouchons)
    try:
        sys.modules.pop("droneload_mission.mission_node", None)
        return importlib.import_module("droneload_mission.mission_node")
    finally:
        for k, ancien in sauvegarde.items():
            if ancien is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = ancien


@pytest.fixture
def noeud_module():
    return _charger_mission_node()


def _stamp(t):
    sec = int(t)
    return SimpleNamespace(sec=sec, nanosec=int(round((t - sec) * 1e9)))


def _pose(t, x=0.0, y=0.0, z=1.5):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=_stamp(t)),
        pose=SimpleNamespace(
            position=SimpleNamespace(x=x, y=y, z=z),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        ),
    )


def test_demander_flux_force_cadence_si_pose_2hz(noeud_module):
    noeud = noeud_module.NoeudMission()
    noeud.vitesse = Vecteur(0.0, 0.0, 0.0)
    for t in (8.0, 8.5, 9.0, 9.5, 10.0):
        noeud._horloge_ns = int(t * 1e9)
        noeud._sur_pose(_pose(t))

    noeud._demander_flux(m.Observation(t=10.0, connecte=True))

    cmds = noeud.srv_commande.appels
    assert len(cmds) == len(noeud_module.FLUX_MESSAGES)
    assert all(c.command == noeud_module.MAV_CMD_SET_MESSAGE_INTERVAL for c in cmds)
    assert [(int(c.param1), round(1e6 / c.param2, 1)) for c in cmds] == list(
        noeud_module.FLUX_MESSAGES)
    assert noeud.srv_flux.appels == []


def test_demander_flux_repli_stream_rate_si_commande_indisponible(noeud_module):
    noeud = noeud_module.NoeudMission()
    noeud.srv_commande.prete = False
    noeud._demander_flux(m.Observation(t=5.0, connecte=True))
    assert noeud.srv_commande.appels == []
    assert len(noeud.srv_flux.appels) == 1
    assert noeud.srv_flux.appels[0].message_rate == 20


def test_demander_flux_stable_a_20hz_puis_redemande_si_chute(noeud_module):
    noeud = noeud_module.NoeudMission()
    noeud.vitesse = Vecteur(0.0, 0.0, 0.0)
    noeud.flux_demandes = True
    noeud.t_flux = 10.0

    # Poses à 20 Hz entre 13,5 et 15,0 s : aucune nouvelle demande attendue.
    for k in range(31):
        t = 13.5 + k * 0.05
        noeud._horloge_ns = int(t * 1e9)
        noeud._sur_pose(_pose(t))
    noeud._demander_flux(m.Observation(t=15.05, connecte=True))
    assert noeud.srv_commande.appels == []
    assert noeud.srv_flux.appels == []

    # Chute à 2 Hz : doit redemander les flux et émettre un avertissement.
    noeud.t_poses.clear()
    for t in (19.0, 19.5, 20.0, 20.5, 21.0):
        noeud._horloge_ns = int(t * 1e9)
        noeud._sur_pose(_pose(t))
    noeud._demander_flux(m.Observation(t=21.1, connecte=True))
    assert len(noeud.srv_commande.appels) == len(noeud_module.FLUX_MESSAGES)
    assert noeud.srv_flux.appels == []
    assert any("Cadence de pose basse" in w for w in noeud.get_logger().warnings)


def test_sur_cible_attache_position_et_attitude_datees(noeud_module):
    noeud = noeud_module.NoeudMission()
    noeud._horloge_ns = int(1.0 * 1e9)
    noeud._sur_pose(_pose(1.0, x=1.0, y=2.0, z=1.5))
    noeud._horloge_ns = int(1.05 * 1e9)
    noeud._sur_pose(_pose(1.05, x=1.2, y=2.1, z=1.5))

    cible = SimpleNamespace(
        header=SimpleNamespace(stamp=_stamp(1.04)),
        point=SimpleNamespace(x=0.3, y=-0.1, z=-1.5),
    )
    noeud._sur_cible(0, cible)

    me = noeud.mesures[0]
    assert me.position == Vecteur(1.2, 2.1, 1.5)
    assert me.attitude == (0.0, 0.0, 0.0, 1.0)


# --------------------------------------------- outils des tests du lot du 14/12

def _noeud(module, **surcharges):
    """NoeudMission avec des paramètres imposés (ex. mission=3)."""
    _FauxNode.surcharges = surcharges
    try:
        return module.NoeudMission()
    finally:
        _FauxNode.surcharges = {}


def _a(noeud, t):
    noeud._horloge_ns = int(round(t * 1e9))


def _vitesse(vx=0.0, vy=0.0, vz=0.0):
    return SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=vx, y=vy, z=vz)))


def _etat(module, connecte=True, arme=False, mode="GUIDED"):
    return module.State(connected=connecte, armed=arme, mode=mode)


def _vision(noeud, texte="aucun ArUco vu"):
    """Un message de /vision/etat, publié par /vision à chaque image."""
    noeud._sur_etat_vision(SimpleNamespace(data=texte))


def _cible(t, x=0.3, y=-0.1, z=-1.5):
    return SimpleNamespace(header=SimpleNamespace(stamp=_stamp(t)),
                           point=SimpleNamespace(x=x, y=y, z=z))


# ---------------------------------------------------- point 1 : batterie

def test_batterie_pack_dans_le_premier_element(noeud_module):
    noeud = _noeud(noeud_module)                      # nb_elements_batterie = 4
    # ArduPilot sans mesure par élément : MAVROS publie cell_voltage = [tension du pack].
    noeud._sur_batterie(SimpleNamespace(cell_voltage=[15.2], voltage=15.2))
    assert noeud.tension == pytest.approx(3.8)
    noeud._sur_batterie(SimpleNamespace(cell_voltage=[3.9, 3.85, 3.8, 3.95], voltage=15.5))
    assert noeud.tension == pytest.approx(3.8)
    noeud._sur_batterie(SimpleNamespace(cell_voltage=[3.9, float("nan"), 3.8, 3.95], voltage=15.6))
    assert noeud.tension == pytest.approx(3.9)
    noeud._sur_batterie(SimpleNamespace(cell_voltage=[], voltage=14.0))
    assert noeud.tension == pytest.approx(3.5)


# ---------------------------------- point 5 : fraîcheur de la pose, datation

def test_pose_et_vitesse_perimees_passent_a_none(noeud_module):
    noeud = _noeud(noeud_module)
    _a(noeud, 1.0)
    noeud._sur_pose(_pose(1.0, x=1.0, y=2.0))
    noeud._sur_vitesse(_vitesse(0.1))
    _a(noeud, 1.45)
    o = noeud._observation()
    assert o.position == Vecteur(1.0, 2.0, 1.5) and o.attitude is not None
    assert o.vitesse == Vecteur(0.1, 0.0, 0.0)
    _a(noeud, 1.0 + noeud_module.AGE_MAX_POSE + 0.05)
    o = noeud._observation()
    assert o.position is None and o.attitude is None and o.vitesse is None


def test_mesure_sans_pose_proche_part_sans_attitude_ni_position(noeud_module):
    noeud = _noeud(noeud_module)
    for t in (1.0, 1.05):
        _a(noeud, t)
        noeud._sur_pose(_pose(t, x=t))
    noeud._sur_cible(0, _cible(1.12))                 # 70 ms après la dernière pose : daté
    assert noeud.mesures[0].position == Vecteur(1.05, 0.0, 1.5)
    noeud._sur_cible(0, _cible(1.30))                 # 250 ms : pose d'un autre instant
    assert noeud.mesures[0].attitude is None and noeud.mesures[0].position is None
    noeud._sur_cible(0, _cible(0.5))                  # avant la première pose
    assert noeud.mesures[0].attitude is None and noeud.mesures[0].position is None


# ------------------------- point 7 : connecte à 2,5 s, PERTE_LIAISON sous 3 s

def test_liaison_heartbeat_1hz_sans_clignotement_et_perte_sous_3s(noeud_module):
    noeud = _noeud(noeud_module, mission=3)
    r = noeud.reglages
    r.duree_stationnaire = 1e6                        # rester en STATIONNAIRE pendant l'essai
    machine = noeud.machine
    machine._passer(m.STATIONNAIRE, 0.0, [])
    machine.t_armement = 0.0
    machine.depart, machine.cap, machine.sol = (0.0, 0.0), (1.0, 0.0), 0.0
    # HEARTBEAT à 1 Hz, phase 0,3489 s : avec l'ancien seuil de 1 s, connecte clignotait.
    # Un HEARTBEAT manqué (4,35 s), puis plus rien après 7,35 s.
    heartbeats = [0.0] + [k + 0.3489 for k in range(8) if k != 4]
    consignes = noeud.publieurs["/mavros/setpoint_velocity/cmd_vel"].messages
    t_dernier = t_perte = None
    n_avant_trou = None
    for i in range(int(12.0 / 0.05)):
        t = i * 0.05
        _a(noeud, t)
        while heartbeats and heartbeats[0] <= t:
            heartbeats.pop(0)
            noeud._sur_etat(_etat(noeud_module, arme=True))
            t_dernier = t
        noeud._sur_pose(_pose(t))
        noeud._sur_vitesse(_vitesse())
        if t_perte is None and t - t_dernier <= r.perte_liaison:
            assert noeud._observation().connecte, t
        if n_avant_trou is None and t >= 4.4:
            n_avant_trou = len(consignes)
        if abs(t - 5.3) < 1e-6:
            # Pendant le HEARTBEAT manqué, la mission continue de commander.
            assert len(consignes) - n_avant_trou >= 15
        noeud._pas()
        if t_perte is None and machine.etat == m.PERTE_LIAISON:
            t_perte = t
    assert not noeud.get_logger().errors
    assert t_perte is not None and t_dernier == pytest.approx(7.35)
    assert r.perte_liaison < t_perte - t_dernier <= r.perte_liaison + 0.05 + 1e-6
    assert t_perte - t_dernier < 3.0                  # GUID_TIMEOUT de la config de référence


def test_flux_pas_de_relance_en_attente_avant_l_origine(noeud_module):
    """Sans GPS, pas de pose avant l'origine : une seule salve de SET_MESSAGE_INTERVAL."""
    noeud = _noeud(noeud_module)
    salve = len(noeud_module.FLUX_MESSAGES)
    for i in range(int(30.0 / 0.05)):
        t = i * 0.05
        _a(noeud, t)
        if i % 20 == 0:
            noeud._sur_etat(_etat(noeud_module, mode="STABILIZE"))
        noeud._pas()
    assert len(noeud.srv_commande.appels) == salve
    # Démarrage : l'origine part, puis une pose absente 5 s après elle est anormale.
    _vision(noeud)
    assert noeud._demarrer(None, SimpleNamespace()).success
    t_origine = None
    for i in range(int(30.0 / 0.05), int(42.0 / 0.05)):
        t = i * 0.05
        _a(noeud, t)
        if i % 20 == 0:
            noeud._sur_etat(_etat(noeud_module, mode="STABILIZE"))
        noeud._pas()
        if t_origine is None and noeud.t_origine is not None:
            t_origine = noeud.t_origine
            assert len(noeud.srv_commande.appels) == salve
        if t_origine is not None and t - t_origine < noeud_module.PERIODE_DEMANDE_FLUX - 0.05:
            assert len(noeud.srv_commande.appels) == salve, t
    assert t_origine is not None
    assert len(noeud.srv_commande.appels) == 3 * salve     # vers +5 s et +10 s après l'origine
    assert not noeud.get_logger().errors


def test_flux_redemandes_seulement_si_mavros_perd_la_pixhawk(noeud_module):
    noeud = _noeud(noeud_module)
    salve = len(noeud_module.FLUX_MESSAGES)
    for i in range(int(12.0 / 0.05)):
        t = i * 0.05
        _a(noeud, t)
        # HEARTBEAT jusqu'à 5 s, trou de 3 s (état en retard), reprise à 8 s ;
        # MAVROS signale la perte de la Pixhawk à 9 s, puis la retrouve à 9,5 s.
        if i % 20 == 0 and (t <= 5.0 or 8.0 <= t < 9.0):
            noeud._sur_etat(_etat(noeud_module, mode="STABILIZE"))
        if abs(t - 9.0) < 1e-6:
            noeud._sur_etat(_etat(noeud_module, connecte=False, mode="STABILIZE"))
        if abs(t - 9.5) < 1e-6:
            noeud._sur_etat(_etat(noeud_module, mode="STABILIZE"))
        noeud._sur_pose(_pose(t))
        noeud._sur_vitesse(_vitesse())
        noeud._pas()
        if t < 9.0:
            assert len(noeud.srv_commande.appels) == salve, t
    assert len(noeud.srv_commande.appels) == 2 * salve


# ----------------------------------------------- point 8 : /mission/demarrer

def test_demarrer_refuse_sans_liaison_mavros(noeud_module):
    noeud = _noeud(noeud_module)
    _vision(noeud)
    rep = noeud._demarrer(None, SimpleNamespace())
    assert rep.success is False and not noeud.demarrage
    _a(noeud, 1.0)
    noeud._sur_etat(_etat(noeud_module, connecte=False, mode="STABILIZE"))
    assert noeud._demarrer(None, SimpleNamespace()).success is False
    noeud._sur_etat(_etat(noeud_module, mode="STABILIZE"))
    _a(noeud, 1.0 + noeud.reglages.perte_liaison + 0.1)          # état périmé
    assert noeud._demarrer(None, SimpleNamespace()).success is False
    assert not noeud.demarrage
    noeud._sur_etat(_etat(noeud_module, mode="STABILIZE"))
    _vision(noeud)
    rep = noeud._demarrer(None, SimpleNamespace())
    assert rep.success and noeud.demarrage


def test_mission3_demarre_sans_vision(noeud_module):
    noeud = _noeud(noeud_module, mission=3)
    assert not [a for a in noeud.abonnements if a.startswith("/vision")]
    _a(noeud, 1.0)
    noeud._sur_etat(_etat(noeud_module, mode="STABILIZE"))
    assert noeud._demarrer(None, SimpleNamespace()).success
    noeud._pas()
    assert noeud.machine.etat == m.ORIGINE
    noeud._pas()
    assert noeud.t_origine is not None                 # DefinirOrigine envoyée
    assert not noeud.get_logger().errors


# ------------------------------------------------ point 2 : /mission/atterrir

def test_atterrir_repond_ce_qui_est_fait(noeud_module):
    noeud = _noeud(noeud_module)
    etats = noeud.publieurs["/mission/etat"].messages
    rep = noeud._atterrir(None, SimpleNamespace())
    assert rep.success and noeud.machine.etat == m.ANNULEE
    assert etats[-1].data.startswith("ANNULEE")                    # publié tout de suite
    rep = noeud._atterrir(None, SimpleNamespace())
    assert rep.success is False and "finie" in rep.message


def test_desarmer_envoie_commandbool_faux(noeud_module):
    noeud = _noeud(noeud_module)
    noeud._executer(m.Desarmer())
    noeud._executer(m.Armer())
    assert [a.value for a in noeud.srv_armement.appels] == [False, True]


# ------------------------------------------------------------- mineurs

def test_descente_a_plat_en_consigne_d_assiette(noeud_module):
    """Assiette nulle au cap donné, vitesses de rotation ignorées, poussée nulle (WP_SPD_DN)."""
    noeud = noeud_module.NoeudMission()
    noeud._executer(m.DescenteAPlat(lacet=math.pi / 2))
    (msg,) = noeud.publieurs["/mavros/setpoint_raw/attitude"].messages
    q = msg.orientation
    assert (q.z, q.w) == pytest.approx((math.sqrt(0.5), math.sqrt(0.5)))
    assert "x" not in vars(q) and "y" not in vars(q)           # laissés à 0 : roulis, tangage nuls
    assert (msg.type_mask, msg.thrust) == (7, 0.0)
    assert not noeud.publieurs["/mavros/setpoint_velocity/cmd_vel"].messages


def test_etat_mission_transient_local(noeud_module):
    qos = _noeud(noeud_module).publieurs["/mission/etat"].qos
    assert qos.durability == "TRANSIENT_LOCAL" and qos.reliability == "RELIABLE"


def test_exception_dans_le_pas_journalisee_sans_arreter_le_noeud(noeud_module):
    noeud = _noeud(noeud_module)

    def panne(_o):
        raise RuntimeError("panne simulée")
    noeud.machine.pas = panne
    noeud._pas()
    assert any("panne simulée" in e for e in noeud.get_logger().errors)


def test_appel_en_echec_journalise(noeud_module):
    noeud = _noeud(noeud_module)
    noeud._executer(m.Pince(lacher=True))

    def mort():
        raise RuntimeError("service mort")
    noeud.srv_commande.rappels[-1](SimpleNamespace(result=mort))
    assert any("service mort" in e for e in noeud.get_logger().errors)


# ----------------------------------------- service /mission/reinitialiser

def test_reinitialiser_noeud_securites_et_attente_nouveau_demarrer(noeud_module):
    noeud = _noeud(noeud_module, demarrage_auto=True)
    assert "/mission/reinitialiser" in noeud.services
    etats = noeud.publieurs["/mission/etat"].messages

    # En ATTENTE initiale : refusé.
    _a(noeud, 1.0)
    noeud._sur_etat(_etat(noeud_module, arme=False, mode="LOITER"))
    assert noeud._reinitialiser(None, SimpleNamespace()).success is False

    # Fin de mission en REPRISE_MANUELLE alors que le pilote vole encore (armé) : refusé.
    noeud.machine.etat = m.REPRISE_MANUELLE
    noeud.id_suivi = 0
    noeud.mesures[0] = m.Mesure(Vecteur(0.1, 0.0, -1.5), t_capture=1.0)
    noeud._sur_etat(_etat(noeud_module, arme=True, mode="LOITER"))
    rep = noeud._reinitialiser(None, SimpleNamespace())
    assert rep.success is False and "armé" in rep.message
    assert noeud.machine.etat == m.REPRISE_MANUELLE

    # État MAVROS périmé (liaison perdue) : refusé même si le dernier état disait désarmé.
    noeud._sur_etat(_etat(noeud_module, arme=False, mode="LOITER"))
    _a(noeud, 1.0 + noeud.reglages.perte_liaison + 0.2)
    rep = noeud._reinitialiser(None, SimpleNamespace())
    assert rep.success is False and "connecté" in rep.message

    # Liaison revenue et drone posé/désarmé : réinitialisation acceptée, retour en ATTENTE.
    noeud._sur_etat(_etat(noeud_module, arme=False, mode="LOITER"))
    rep = noeud._reinitialiser(None, SimpleNamespace())
    assert rep.success and noeud.machine.etat == m.ATTENTE
    assert not noeud.demarrage                         # même avec demarrage_auto=True au lancement
    assert noeud.id_suivi is None and noeud.mesures == {}
    assert etats[-1].data == "ATTENTE"

    # Les pas suivants ne redémarrent pas seuls : /mission/demarrer est indispensable.
    for dt in (0.05, 0.10, 0.15):
        _a(noeud, 3.7 + dt)
        noeud._pas()
    assert noeud.machine.etat == m.ATTENTE

    _vision(noeud)
    assert noeud._demarrer(None, SimpleNamespace()).success
    _a(noeud, 3.9)
    noeud._pas()
    assert noeud.machine.etat == m.ORIGINE


# ==================================================== lot du 22/12 : sécurité

def _passer(noeud, etat, t):
    """Impose un état à la machine du nœud, commandes de transition exécutées."""
    cmds = []
    noeud.machine._passer(etat, t, cmds)
    for c in cmds:
        noeud._executer(c)


def _en_vol(module, etat, **surcharges):
    """Nœud de mission 1 qui finit son décollage à t = 1 s, puis passe dans `etat`."""
    noeud = _noeud(module, **surcharges)
    _a(noeud, 1.0)
    noeud._sur_etat(_etat(module, arme=True))
    noeud._sur_pose(_pose(1.0))
    noeud._sur_vitesse(_vitesse())
    machine = noeud.machine
    machine.t_armement, machine.t_derniere_liaison = 0.0, 1.0
    machine.depart, machine.cap, machine.sol = (0.0, 0.0), (1.0, 0.0), 0.0
    machine.etat = m.DECOLLAGE
    noeud._pas()                                       # hauteur de vol atteinte : 1re étape
    assert machine.etat == m.RECHERCHE and not noeud.get_logger().errors
    _passer(noeud, etat, 1.0)
    return noeud


def test_landing_target_seulement_pendant_precision_landing(noeud_module):
    noeud = _en_vol(noeud_module, m.APPROCHE)
    relayes = noeud.publieurs["/mavros/landing_target/raw"].messages
    noeud._sur_cible(0, _cible(1.0))
    assert relayes == []                               # approche : la Pixhawk ne voit rien

    _passer(noeud, m.PRECISION_LANDING, 1.0)
    noeud._sur_cible(0, _cible(1.0))
    assert len(relayes) == 1

    # Le pilote reprend la main : plus rien ne part, son LAND restera vertical.
    noeud._sur_etat(_etat(noeud_module, arme=True, mode="LOITER"))
    noeud._pas()
    assert noeud.machine.etat == m.REPRISE_MANUELLE
    noeud._sur_cible(0, _cible(1.0))
    assert len(relayes) == 1
    assert not noeud.get_logger().errors


def test_atterrir_pendant_l_approche_ne_relaie_rien(noeud_module):
    noeud = _en_vol(noeud_module, m.APPROCHE)
    assert noeud._atterrir(None, SimpleNamespace()).success
    noeud._pas()
    assert [r.custom_mode for r in noeud.srv_mode.appels] == ["LAND"]
    noeud._sur_cible(0, _cible(1.0))
    assert noeud.publieurs["/mavros/landing_target/raw"].messages == []


# --------------------------- pas de décollage sans /vision vivante (contrat v5)

def test_demarrer_refuse_sans_vision(noeud_module):
    noeud = _noeud(noeud_module)                       # mission 1, vise l'ArUco 0
    assert "/vision/etat" in noeud.abonnements
    _a(noeud, 1.0)
    noeud._sur_etat(_etat(noeud_module, mode="STABILIZE"))

    rep = noeud._demarrer(None, SimpleNamespace())     # /vision jamais lancée
    assert rep.success is False and "/vision" in rep.message and not noeud.demarrage

    _vision(noeud)
    _a(noeud, 1.0 + noeud_module.AGE_MAX_VISION + 0.1)          # /vision arrêtée depuis
    rep = noeud._demarrer(None, SimpleNamespace())
    assert rep.success is False and "/vision" in rep.message and not noeud.demarrage

    _vision(noeud, "ERREUR caméra : aucune image depuis 2 s")   # panne annoncée
    rep = noeud._demarrer(None, SimpleNamespace())
    assert rep.success is False and "aucune image depuis 2 s" in rep.message
    assert not noeud.demarrage

    _vision(noeud)                                     # /vision relancée
    assert noeud._demarrer(None, SimpleNamespace()).success and noeud.demarrage


def test_pas_d_armement_si_la_vision_s_arrete_apres_demarrer(noeud_module):
    """/vision tombe entre /mission/demarrer et l'armement : on attend, puis on renonce."""
    noeud = _noeud(noeud_module)
    noeud.machine._passer(m.ARMEMENT, 0.0, [])
    delai = noeud.reglages.delai_armement
    t = 0.0
    while noeud.machine.etat == m.ARMEMENT and t < delai + 5:
        t += 0.05
        _a(noeud, t)
        noeud._sur_etat(_etat(noeud_module))
        noeud._sur_pose(_pose(t, z=0.0))
        noeud._pas()
    assert noeud.srv_armement.appels == []
    assert noeud.machine.etat == m.ECHEC and "/vision" in noeud.machine.raison
    assert t == pytest.approx(delai, abs=0.2)
    assert not noeud.get_logger().errors


def test_armement_des_que_la_vision_repond(noeud_module):
    noeud = _noeud(noeud_module)
    noeud.machine._passer(m.ARMEMENT, 0.0, [])
    _a(noeud, 1.0)
    noeud._sur_etat(_etat(noeud_module))
    noeud._sur_pose(_pose(1.0, z=0.0))
    noeud._pas()
    assert noeud.srv_armement.appels == []
    _vision(noeud, "ArUco 0 vu, hauteur inconnue")     # au sol, pas d'écart, mais elle tourne
    noeud._pas()
    assert [a.value for a in noeud.srv_armement.appels] == [True]


def test_mission3_arme_sans_vision(noeud_module):
    noeud = _noeud(noeud_module, mission=3)
    noeud.machine._passer(m.ARMEMENT, 0.0, [])
    _a(noeud, 1.0)
    noeud._sur_etat(_etat(noeud_module))
    noeud._sur_pose(_pose(1.0, z=0.0))
    noeud._pas()
    assert [a.value for a in noeud.srv_armement.appels] == [True]
