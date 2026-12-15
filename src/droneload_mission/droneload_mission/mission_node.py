"""Nœud /mission : relie la machine à états (machine.py) à MAVROS.

Paramètre `mission` :
- 1 : décollage à 1,5 m, recherche de l'ArUco 0 devant le nez, precision landing dessus ;
- 2 : décollage posé sur l'ArUco 0 avec l'ArUco 1 collé à côté, largage sur l'ArUco 1 à 1,0 m,
  remontée, puis precision landing sur l'ArUco 0 (sans recherche) ;
- 3 : décollage à la hauteur de vol, stationnaire au-dessus du point de décollage, LAND sur place
  (sans vision) ;
- 4 : décollage posé sur l'ArUco 0, centrage dessus à la hauteur de vol, puis posé dessus (sans
  recherche ; ArUco non vu ou perdu = LAND sur place).

Entrées : état, position, vitesse et attitude de la Pixhawk par MAVROS, télémètre, batterie,
`/vision/cible_<id>` pour chaque ArUco du plan. Sorties : appels de service MAVROS, consignes
GUIDED, ordre de la pince (MAV_CMD_DO_GRIPPER) et, pour l'ArUco de posé, relais des mesures en
LANDING_TARGET vers le precision landing d'ArduPilot.

Démarrage : `ros2 service call /mission/demarrer std_srvs/srv/Trigger` (ou paramètre
`demarrage_auto`). Atterrissage sur place demandé par l'opérateur : `/mission/atterrir`. Le
pilote de sécurité reprend la main à tout instant en changeant de mode sur la radio : la mission
le détecte et n'envoie plus rien.
"""

import dataclasses
import math
from collections import deque

import rclpy
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from mavros_msgs.msg import LandingTarget, State
from mavros_msgs.srv import CommandBool, CommandLong, CommandTOL, SetMode, StreamRate
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, Range
from std_msgs.msg import String
from std_srvs.srv import Trigger

from . import machine as m
from .geometrie import Vecteur, angles_landing_target

MAV_FRAME_BODY_FRD = 12           # valeur MAVLink ; les constantes de LandingTarget.msg sont décalées
LANDING_TARGET_TYPE_VISION_FIDUCIAL = 2
MAV_CMD_DO_GRIPPER = 211
MAV_CMD_SET_MESSAGE_INTERVAL = 511
FLUX_MESSAGES = ((30, 30.0), (32, 20.0), (132, 20.0), (1, 2.0), (49, 1.0))
CADENCE_POSE_MIN_HZ = 10.0
PERIODE_DEMANDE_FLUX = 5.0


def reglages_depuis_parametres(noeud):
    """Chaque champ de machine.Reglages devient un paramètre ROS de même nom et même défaut."""
    valeurs = {}
    for f in dataclasses.fields(m.Reglages):
        if f.name == "position_camera":
            pos = noeud.declare_parameter("position_camera", [0.0, 0.0, 0.0]).value
            valeurs[f.name] = Vecteur(*[float(v) for v in pos])
        else:
            # Typage dynamique : « 2 » écrit dans le YAML pour une valeur réelle reste accepté.
            valeur = noeud.declare_parameter(
                f.name, float(f.default), ParameterDescriptor(dynamic_typing=True)).value
            valeurs[f.name] = float(valeur)
    return m.Reglages(**valeurs)


class NoeudMission(Node):
    def __init__(self):
        super().__init__("mission")
        p = self.declare_parameter
        self.reglages = reglages_depuis_parametres(self)
        numero = int(p("mission", 1).value)
        methode_pose = p("methode_pose", "A").value
        self.plan = m.plan_mission(numero, methode_pose)
        self.nb_elements = p("nb_elements_batterie", 4).value
        self.origine_lat = p("origine_latitude", 48.85).value
        self.origine_lon = p("origine_longitude", 2.29).value
        self.demarrage = bool(p("demarrage_auto", False).value)
        self.topic_telemetre = p("topic_telemetre", "/mavros/rangefinder_pub").value
        frequence = p("frequence_hz", 20.0).value

        self.machine = m.Machine(self.reglages, self.plan)
        self.etat_mavros = None
        self.t_etat_mavros = None
        self.pose = None
        self.vitesse = None
        self.hauteur_telemetre = None
        self.t_telemetre = None
        self.tension = None
        self.origine_recue = False
        self.mesures = {}
        self.id_suivi = None                        # ArUco relayé en LANDING_TARGET
        self.attitudes = deque(maxlen=100)          # (temps, quaternion) pour dater l'attitude
        self.positions = deque(maxlen=100)          # (temps, Vecteur) pour dater la position
        self.t_poses = deque(maxlen=40)             # instants de réception de pose (cadence)
        self.t_flux = -1e9
        self.flux_demandes = False
        self.forcer_atterrissage = False
        self.dernier_etat_publie = None

        qos_etat = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, "/mavros/state", self._sur_etat, qos_etat)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._sur_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "/mavros/local_position/velocity_local",
                                 self._sur_vitesse, qos_profile_sensor_data)
        self.create_subscription(Range, self.topic_telemetre, self._sur_telemetre,
                                 qos_profile_sensor_data)
        self.create_subscription(BatteryState, "/mavros/battery", self._sur_batterie,
                                 qos_profile_sensor_data)
        self.create_subscription(GeoPointStamped, "/mavros/global_position/gp_origin",
                                 self._sur_origine, qos_profile_sensor_data)
        for ident in sorted({e.ident for e in self.plan if e.ident is not None}):
            self.create_subscription(PointStamped, f"/vision/cible_{ident}",
                                     lambda msg, i=ident: self._sur_cible(i, msg), 10)

        self.pub_origine = self.create_publisher(GeoPointStamped,
                                                 "/mavros/global_position/set_gp_origin", 10)
        self.pub_position = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.pub_vitesse = self.create_publisher(TwistStamped, "/mavros/setpoint_velocity/cmd_vel", 10)
        self.pub_cible_fc = self.create_publisher(LandingTarget, "/mavros/landing_target/raw", 10)
        self.pub_etat = self.create_publisher(String, "/mission/etat", 10)

        self.srv_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.srv_armement = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.srv_decollage = self.create_client(CommandTOL, "/mavros/cmd/takeoff")
        self.srv_commande = self.create_client(CommandLong, "/mavros/cmd/command")
        self.srv_flux = self.create_client(StreamRate, "/mavros/set_stream_rate")

        self.create_service(Trigger, "/mission/demarrer", self._demarrer)
        self.create_service(Trigger, "/mission/atterrir", self._atterrir)
        self.create_timer(1.0 / frequence, self._pas)
        etapes = ", ".join(type(e).__name__ + (f" ArUco {e.ident}" if e.ident is not None else "")
                           for e in self.plan)
        self.get_logger().info(f"Mission {numero} prête ({etapes}). En attente de /mission/demarrer.")

    # ------------------------------------------------------------ entrées

    def maintenant(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _sur_etat(self, msg):
        self.etat_mavros, self.t_etat_mavros = msg, self.maintenant()

    def _sur_pose(self, msg):
        self.pose = msg
        t = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        pp = msg.pose.position
        q = msg.pose.orientation
        self.attitudes.append((t, (q.x, q.y, q.z, q.w)))
        self.positions.append((t, Vecteur(pp.x, pp.y, pp.z)))
        self.t_poses.append(self.maintenant())

    def _sur_vitesse(self, msg):
        v = msg.twist.linear
        self.vitesse = Vecteur(v.x, v.y, v.z)

    def _sur_telemetre(self, msg):
        if msg.min_range <= msg.range <= msg.max_range and math.isfinite(msg.range):
            self.hauteur_telemetre, self.t_telemetre = float(msg.range), self.maintenant()

    def _sur_batterie(self, msg):
        if msg.cell_voltage and all(math.isfinite(c) and c > 0 for c in msg.cell_voltage):
            self.tension = min(msg.cell_voltage)
        elif math.isfinite(msg.voltage) and msg.voltage > 0 and self.nb_elements > 0:
            self.tension = msg.voltage / self.nb_elements

    def _sur_origine(self, _msg):
        if not self.origine_recue:
            self.get_logger().info("Origine EKF confirmée par la Pixhawk")
        self.origine_recue = True

    @staticmethod
    def _plus_proche(echantillons, t):
        if not echantillons:
            return None
        return min(echantillons, key=lambda e: abs(e[0] - t))[1]

    def _attitude_a(self, t):
        return self._plus_proche(self.attitudes, t)

    def _position_a(self, t):
        return self._plus_proche(self.positions, t)

    def _sur_cible(self, ident, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        v = Vecteur(msg.point.x, msg.point.y, msg.point.z)
        self.mesures[ident] = m.Mesure(v, t, self._attitude_a(t), self._position_a(t))
        if ident == self.id_suivi:
            self._relayer_landing_target(msg, v)

    def _relayer_landing_target(self, msg, v):
        """LANDING_TARGET en BODY_FRD. MAVROS convertit la position FLU → FRD et la marque
        valide ; ArduPilot en tire la ligne de visée (position / distance). Les angles sont
        remplis aussi, au cas où la position ne serait pas prise."""
        try:
            ax, ay = angles_landing_target(v)
        except ValueError:
            return
        lt = LandingTarget()
        lt.header.stamp = msg.header.stamp
        lt.header.frame_id = "base_link"
        lt.target_num = 0
        lt.frame = MAV_FRAME_BODY_FRD
        lt.angle = [float(ax), float(ay)]
        lt.distance = float(v.norme())
        lt.size = [0.0, 0.0]
        lt.pose.position.x, lt.pose.position.y, lt.pose.position.z = v.x, v.y, v.z
        lt.pose.orientation.w = 1.0
        lt.type = LANDING_TARGET_TYPE_VISION_FIDUCIAL
        self.pub_cible_fc.publish(lt)

    def _demarrer(self, _req, rep):
        if self.machine.etat != m.ATTENTE:
            rep.success, rep.message = False, f"mission déjà en cours ({self.machine.etat})"
        else:
            self.demarrage = True
            rep.success, rep.message = True, "démarrage demandé"
        return rep

    def _atterrir(self, _req, rep):
        self.forcer_atterrissage = True
        rep.success, rep.message = True, "atterrissage demandé"
        return rep

    # --------------------------------------------------------------- pas

    def _observation(self):
        t = self.maintenant()
        e = self.etat_mavros
        connecte = (e is not None and e.connected and self.t_etat_mavros is not None
                    and t - self.t_etat_mavros < 1.0)
        position = attitude = None
        if self.pose is not None:
            pp = self.pose.pose.position
            q = self.pose.pose.orientation
            position, attitude = Vecteur(pp.x, pp.y, pp.z), (q.x, q.y, q.z, q.w)
        hauteur = (self.hauteur_telemetre if self.t_telemetre is not None
                   and t - self.t_telemetre < 0.5 else None)
        return m.Observation(
            t=t, connecte=connecte, arme=bool(e.armed) if e else False,
            mode=e.mode if e else "", position=position, vitesse=self.vitesse,
            attitude=attitude, hauteur_telemetre=hauteur, tension_element=self.tension,
            origine_recue=self.origine_recue, demarrage=self.demarrage,
            mesures=dict(self.mesures))

    def _pas(self):
        o = self._observation()
        self._demander_flux(o)
        cmds = self.machine.forcer_atterrissage(o.t) if self.forcer_atterrissage else []
        self.forcer_atterrissage = False
        for c in cmds + self.machine.pas(o):
            self._executer(c)
        if self.machine.etat != self.dernier_etat_publie:
            self.dernier_etat_publie = self.machine.etat
            texte = self.machine.etat + (f" ({self.machine.raison})" if self.machine.raison else "")
            self.pub_etat.publish(String(data=texte))

    def _cadence_pose(self, t):
        """Cadence mesurée de `/mavros/local_position/pose` sur les 2 dernières secondes (Hz)."""
        recents = [ts for ts in self.t_poses if t - ts <= 2.0]
        if len(recents) < 2 or t - recents[-1] > 1.0:
            return 0.0
        duree = recents[-1] - recents[0]
        return (len(recents) - 1) / duree if duree > 1e-3 else 0.0

    def _demander_flux(self, o):
        """Force les flux à 20 Hz au démarrage et les redemande si la cadence tombe sous 10 Hz."""
        if not o.connecte:
            self.flux_demandes = False
            return
        if o.t - self.t_flux < PERIODE_DEMANDE_FLUX:
            return
        cadence = self._cadence_pose(o.t)
        if not (not self.flux_demandes or self.pose is None or self.vitesse is None
                or cadence < CADENCE_POSE_MIN_HZ):
            return
        prete_cmd = self.srv_commande.service_is_ready()
        prete_flux = self.srv_flux.service_is_ready()
        if not (prete_cmd or prete_flux):
            return
        self.t_flux = o.t
        if self.flux_demandes and self.pose is not None and cadence < CADENCE_POSE_MIN_HZ:
            self.get_logger().warning(
                f"Cadence de pose basse ({cadence:.1f} Hz), nouvelle demande de flux à 20 Hz")
        if prete_cmd:
            for msg_id, hz in FLUX_MESSAGES:
                self.srv_commande.call_async(CommandLong.Request(
                    command=MAV_CMD_SET_MESSAGE_INTERVAL,
                    param1=float(msg_id), param2=1e6 / hz))
        elif prete_flux:
            self.srv_flux.call_async(StreamRate.Request(
                stream_id=0, message_rate=20, on_off=True))
        self.flux_demandes = True

    def _appeler(self, client, requete, texte):
        if not client.service_is_ready():
            self.get_logger().warning(f"{texte} : service MAVROS indisponible")
            return
        futur = client.call_async(requete)

        def fin(f):
            r = f.result()
            ok = r is not None and (getattr(r, "success", None) or getattr(r, "mode_sent", None))
            if ok:
                self.get_logger().info(f"{texte} : accepté")
            else:
                self.get_logger().warning(f"{texte} : refusé par la Pixhawk ({r})")
        futur.add_done_callback(fin)

    def _executer(self, c):
        if isinstance(c, m.Journal):
            self.get_logger().info(c.texte)
        elif isinstance(c, m.DefinirOrigine):
            msg = GeoPointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.position.latitude = float(self.origine_lat)
            msg.position.longitude = float(self.origine_lon)
            msg.position.altitude = 0.0
            self.pub_origine.publish(msg)
        elif isinstance(c, m.ChangerMode):
            self._appeler(self.srv_mode, SetMode.Request(custom_mode=c.mode), f"mode {c.mode}")
        elif isinstance(c, m.Armer):
            self._appeler(self.srv_armement, CommandBool.Request(value=True), "armement")
        elif isinstance(c, m.Decoller):
            self._appeler(self.srv_decollage, CommandTOL.Request(altitude=float(c.hauteur)),
                          "décollage")
        elif isinstance(c, m.Pince):
            # param1 : numéro de pince (ignoré par ArduPilot), param2 : 0 libère, 1 serre.
            req = CommandLong.Request(command=MAV_CMD_DO_GRIPPER, param1=1.0,
                                      param2=0.0 if c.lacher else 1.0)
            self._appeler(self.srv_commande, req, "largage" if c.lacher else "serrage de la pince")
        elif isinstance(c, m.SuivreCible):
            self.id_suivi = c.ident
        elif isinstance(c, m.ConsignePosition):
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = c.x, c.y, c.z
            msg.pose.orientation.z = math.sin(c.lacet / 2)
            msg.pose.orientation.w = math.cos(c.lacet / 2)
            self.pub_position.publish(msg)
        elif isinstance(c, m.ConsigneVitesse):
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = c.vx, c.vy, c.vz
            self.pub_vitesse.publish(msg)


def main():
    rclpy.init()
    noeud = NoeudMission()
    try:
        rclpy.spin(noeud)
    except KeyboardInterrupt:
        pass
    finally:
        noeud.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
