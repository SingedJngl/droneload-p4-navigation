"""Tests unitaires de NoeudMission hors ROS (avec bouchons minimaux pour rclpy/mavros_msgs)."""

import importlib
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

    def service_is_ready(self):
        return self.prete

    def call_async(self, req):
        self.appels.append(req)
        f = SimpleNamespace(add_done_callback=lambda _cb: None, result=lambda: None)
        return f


class _FauxLogger:
    def __init__(self):
        self.infos = []
        self.warnings = []

    def info(self, msg):
        self.infos.append(msg)

    def warning(self, msg):
        self.warnings.append(msg)


class _FauxNode:
    def __init__(self, name):
        self._name = name
        self._horloge_ns = 0
        self._logger = _FauxLogger()

    def declare_parameter(self, _nom, defaut, _desc=None):
        return SimpleNamespace(value=defaut)

    def create_subscription(self, *_args, **_kwargs):
        return None

    def create_publisher(self, *_args, **_kwargs):
        return SimpleNamespace(publish=lambda _m: None)

    def create_client(self, _srv, nom):
        return _FauxClient(nom)

    def create_service(self, *_args, **_kwargs):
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


def _charger_mission_node():
    """Importe mission_node avec des modules ROS factices sans polluer sys.modules."""
    def msg_cls(nom):
        return type(nom, (), {"__init__": lambda self, **kw: self.__dict__.update(kw)})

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
    rclpy_qos.DurabilityPolicy = SimpleNamespace(TRANSIENT_LOCAL=1)
    rclpy_qos.ReliabilityPolicy = SimpleNamespace(RELIABLE=1)
    rclpy_qos.QoSProfile = lambda **_kw: None
    rclpy_qos.qos_profile_sensor_data = None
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
