"""Nœud /mission : relie la machine à états (machine.py) à MAVROS.

Entrées : état, position, vitesse et attitude de la Pixhawk par MAVROS, télémètre, batterie,
`/vision/cible`. Sorties : appels de service MAVROS et consignes GUIDED. En méthode A, chaque
mesure de la vision est aussi relayée à la Pixhawk en LANDING_TARGET, ce qui nourrit le
Precision Landing d'ArduPilot.

Démarrage : `ros2 service call /mission/demarrer std_srvs/srv/Trigger` (ou paramètre
`demarrage_auto`). Arrêt propre en vol : `/mission/atterrir`. Le pilote de sécurité reprend la
main à tout instant en changeant de mode sur la radio : la mission le détecte et s'arrête.
"""

import math
from collections import deque

import rclpy
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from mavros_msgs.msg import LandingTarget, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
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


class NoeudMission(Node):
    def __init__(self):
        super().__init__("mission")
        p = self.declare_parameter
        pos = p("position_camera", [0.0, 0.0, 0.0]).value
        self.reglages = m.Reglages(
            methode=p("methode", "A").value,
            hauteur_vol=p("hauteur_vol", 1.2).value,
            duree_confirmation=p("duree_confirmation", 0.5).value,
            perte_cible=p("perte_cible", 0.5).value,
            retour_recherche=p("retour_recherche", 3.0).value,
            duree_recherche_max=p("duree_recherche_max", 30.0).value,
            duree_mission_max=p("duree_mission_max", 240.0).value,
            gain_xy=p("gain_xy", 0.8).value,
            vitesse_xy_max=p("vitesse_xy_max", 0.3).value,
            gain_z=p("gain_z", 1.0).value,
            vitesse_z_max=p("vitesse_z_max", 0.3).value,
            zone_morte=p("zone_morte", 0.03).value,
            ecart_max=p("ecart_max", 0.10).value,
            vitesse_max=p("vitesse_max", 0.15).value,
            duree_stable=p("duree_stable", 1.0).value,
            vitesse_descente=p("vitesse_descente", 0.25).value,
            hauteur_finale=p("hauteur_finale", 0.40).value,
            position_camera=Vecteur(*[float(v) for v in pos]),
            tension_atterrissage=p("tension_atterrissage", 3.5).value,
        )
        self.nb_elements = p("nb_elements_batterie", 4).value
        self.origine_lat = p("origine_latitude", 48.85).value
        self.origine_lon = p("origine_longitude", 2.29).value
        self.demarrage = bool(p("demarrage_auto", False).value)
        self.topic_telemetre = p("topic_telemetre", "/mavros/distance_sensor/rangefinder_pub").value
        frequence = p("frequence_hz", 20.0).value

        self.machine = m.Machine(self.reglages)
        self.etat_mavros = None
        self.t_etat_mavros = None
        self.pose = None
        self.vitesse = None
        self.hauteur_telemetre = None
        self.t_telemetre = None
        self.tension = None
        self.origine_recue = False
        self.mesure = None
        self.attitudes = deque(maxlen=100)          # (temps, quaternion) pour dater l'attitude
        self.t_flux = -1e9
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
        self.create_subscription(PointStamped, "/vision/cible", self._sur_cible, 10)

        self.pub_origine = self.create_publisher(GeoPointStamped,
                                                 "/mavros/global_position/set_gp_origin", 10)
        self.pub_position = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.pub_vitesse = self.create_publisher(TwistStamped, "/mavros/setpoint_velocity/cmd_vel", 10)
        self.pub_cible_fc = self.create_publisher(LandingTarget, "/mavros/landing_target/raw", 10)
        self.pub_etat = self.create_publisher(String, "/mission/etat", 10)

        self.srv_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.srv_armement = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.srv_decollage = self.create_client(CommandTOL, "/mavros/cmd/takeoff")
        self.srv_flux = self.create_client(StreamRate, "/mavros/set_stream_rate")

        self.create_service(Trigger, "/mission/demarrer", self._demarrer)
        self.create_service(Trigger, "/mission/atterrir", self._atterrir)
        self.create_timer(1.0 / frequence, self._pas)
        self.get_logger().info(f"Mission prête, méthode {self.reglages.methode}. "
                               "En attente de /mission/demarrer.")

    # ------------------------------------------------------------ entrées

    def maintenant(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _sur_etat(self, msg):
        self.etat_mavros, self.t_etat_mavros = msg, self.maintenant()

    def _sur_pose(self, msg):
        self.pose = msg
        q = msg.pose.orientation
        self.attitudes.append((Time.from_msg(msg.header.stamp).nanoseconds / 1e9,
                               (q.x, q.y, q.z, q.w)))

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

    def _attitude_a(self, t):
        if not self.attitudes:
            return None
        return min(self.attitudes, key=lambda a: abs(a[0] - t))[1]

    def _sur_cible(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        v = Vecteur(msg.point.x, msg.point.y, msg.point.z)
        self.mesure = m.Mesure(v, t, self._attitude_a(t))
        if self.reglages.methode == "A":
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
            origine_recue=self.origine_recue, demarrage=self.demarrage, mesure=self.mesure)

    def _pas(self):
        o = self._observation()
        self._demander_flux(o)
        cmds = self.machine.forcer_atterrissage(o.t) if self.forcer_atterrissage else []
        self.forcer_atterrissage = False
        for c in cmds + self.machine.pas(o):
            self._executer(c, o)
        if self.machine.etat != self.dernier_etat_publie:
            self.dernier_etat_publie = self.machine.etat
            texte = self.machine.etat + (f" ({self.machine.raison})" if self.machine.raison else "")
            self.pub_etat.publish(String(data=texte))

    def _demander_flux(self, o):
        """ArduPilot n'émet la position que si on la demande (piège noté dans sitl/README.md)."""
        if o.connecte and (self.pose is None or self.vitesse is None) and o.t - self.t_flux > 3.0:
            self.t_flux = o.t
            if self.srv_flux.service_is_ready():
                self.srv_flux.call_async(StreamRate.Request(stream_id=0, message_rate=20,
                                                            on_off=True))

    def _appeler(self, client, requete, texte):
        if not client.service_is_ready():
            self.get_logger().warning(f"{texte} : service MAVROS indisponible")
            return
        futur = client.call_async(requete)

        def fin(f):
            r = f.result()
            ok = r is not None and (getattr(r, "success", None) or getattr(r, "mode_sent", None))
            if not ok:
                self.get_logger().warning(f"{texte} : refusé par la Pixhawk ({r})")
        futur.add_done_callback(fin)

    def _executer(self, c, o):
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
