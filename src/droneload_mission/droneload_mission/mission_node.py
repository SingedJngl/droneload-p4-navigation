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
`/vision/cible_<id>` pour chaque ArUco du plan, `/vision/etat` comme signe de vie de /vision.
Sorties : appels de service MAVROS, consignes GUIDED, ordre de la pince (MAV_CMD_DO_GRIPPER) et,
pour l'ArUco de posé, relais des mesures en LANDING_TARGET vers le precision landing d'ArduPilot.
Ce relais n'est ouvert que pendant PRECISION_LANDING : hors de cet état, tout LAND (pilote,
opérateur, repli) reste sur place.

Démarrage : `ros2 service call /mission/demarrer std_srvs/srv/Trigger` (ou paramètre
`demarrage_auto`). Refusé tant que MAVROS n'est pas connecté à la Pixhawk ou, si la mission vise
un ArUco, tant que /vision ne tourne pas (elle n'arme pas non plus). Atterrissage sur place
demandé par l'opérateur : `/mission/atterrir`. Avant le décollage, il annule la mission
(désarmement si l'armement a pris) ; il répond `success: false` si la mission est finie ou si
un posé ou une annulation est déjà en cours. Réinitialisation entre deux tentatives :
`/mission/reinitialiser` remet la mission en `ATTENTE` (refusé si la mission tourne, sans liaison
MAVROS ou drone armé) et attend un nouvel appel à `/mission/demarrer`. Le pilote de sécurité
reprend la main à tout instant en changeant de mode sur la radio : la mission le détecte et
n'envoie plus rien.
"""

import dataclasses
import math
import traceback
from collections import deque

import rclpy
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from mavros_msgs.msg import AttitudeTarget, LandingTarget, State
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
# Âge maximal de la pose et de la vitesse EKF : 10 périodes du flux à 20 Hz. Au-delà, la
# machine les reçoit à None, comme si elles manquaient.
AGE_MAX_POSE = 0.5
# Écart maximal entre une capture et la pose qui la date : 2 périodes à 20 Hz. Au-delà, la
# mesure part sans attitude ni position à la capture, plutôt qu'avec une pose d'un autre instant.
ECART_MAX_DATATION = 0.1
# Âge maximal du dernier /vision/etat, publié à chaque image (contrat v5). Au-delà, /vision ne
# tourne pas.
AGE_MAX_VISION = 1.0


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
        self.t_pose = None                          # réception de la dernière pose
        self.vitesse = None
        self.t_vitesse = None                       # réception de la dernière vitesse
        self.hauteur_telemetre = None
        self.t_telemetre = None
        self.tension = None
        self.origine_recue = False
        self.t_origine = None                       # premier envoi de l'origine EKF
        self.t_vision = None                        # réception du dernier /vision/etat
        self.erreur_vision = ""                     # panne annoncée par /vision, ou vide
        self.mesures = {}
        self.id_suivi = None                        # ArUco relayé en LANDING_TARGET, ou aucun
        self.attitudes = deque(maxlen=100)          # (temps, quaternion) pour dater l'attitude
        self.positions = deque(maxlen=100)          # (temps, Vecteur) pour dater la position
        self.t_poses = deque(maxlen=40)             # instants de réception de pose (cadence)
        self.t_flux = -1e9
        self.flux_demandes = False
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
        ids = sorted({e.ident for e in self.plan if e.ident is not None})
        for ident in ids:
            self.create_subscription(PointStamped, f"/vision/cible_{ident}",
                                     lambda msg, i=ident: self._sur_cible(i, msg), 10)
        # Sans ArUco dans le plan (mission 3), la vision n'est ni écoutée ni exigée.
        self.vision_requise = bool(ids)
        if self.vision_requise:
            self.create_subscription(String, "/vision/etat", self._sur_etat_vision, 10)

        self.pub_origine = self.create_publisher(GeoPointStamped,
                                                 "/mavros/global_position/set_gp_origin", 10)
        self.pub_position = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.pub_vitesse = self.create_publisher(TwistStamped, "/mavros/setpoint_velocity/cmd_vel", 10)
        self.pub_assiette = self.create_publisher(AttitudeTarget,
                                                  "/mavros/setpoint_raw/attitude", 10)
        self.pub_cible_fc = self.create_publisher(LandingTarget, "/mavros/landing_target/raw", 10)
        # Publié au changement seulement : TRANSIENT_LOCAL rend l'état courant à un abonné
        # arrivé après coup (ros2 topic echo lancé en cours de mission).
        self.pub_etat = self.create_publisher(String, "/mission/etat", qos_etat)

        self.srv_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.srv_armement = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.srv_decollage = self.create_client(CommandTOL, "/mavros/cmd/takeoff")
        self.srv_commande = self.create_client(CommandLong, "/mavros/cmd/command")
        self.srv_flux = self.create_client(StreamRate, "/mavros/set_stream_rate")

        self.create_service(Trigger, "/mission/demarrer", self._demarrer)
        self.create_service(Trigger, "/mission/atterrir", self._atterrir)
        self.create_service(Trigger, "/mission/reinitialiser", self._reinitialiser)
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
        self.pose, self.t_pose = msg, self.maintenant()
        t = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        pp = msg.pose.position
        q = msg.pose.orientation
        self.attitudes.append((t, (q.x, q.y, q.z, q.w)))
        self.positions.append((t, Vecteur(pp.x, pp.y, pp.z)))
        self.t_poses.append(self.t_pose)

    def _sur_vitesse(self, msg):
        v = msg.twist.linear
        self.vitesse, self.t_vitesse = Vecteur(v.x, v.y, v.z), self.maintenant()

    def _sur_telemetre(self, msg):
        if msg.min_range <= msg.range <= msg.max_range and math.isfinite(msg.range):
            self.hauteur_telemetre, self.t_telemetre = float(msg.range), self.maintenant()

    def _sur_batterie(self, msg):
        """Tension par élément. Sans mesure par élément, ArduPilot met la tension du pack dans
        le premier élément de BATTERY_STATUS, et MAVROS publie cell_voltage = [pack]. On ne
        prend donc cell_voltage que s'il a un élément par cellule (nb_elements_batterie)."""
        cellules = list(msg.cell_voltage)
        if (len(cellules) == self.nb_elements
                and all(math.isfinite(c) and c > 0 for c in cellules)):
            self.tension = min(cellules)
        elif math.isfinite(msg.voltage) and msg.voltage > 0 and self.nb_elements > 0:
            self.tension = msg.voltage / self.nb_elements

    def _sur_origine(self, _msg):
        if not self.origine_recue:
            self.get_logger().info("Origine EKF confirmée par la Pixhawk")
        self.origine_recue = True

    def _sur_etat_vision(self, msg):
        self.t_vision = self.maintenant()
        self.erreur_vision = msg.data if msg.data.startswith("ERREUR") else ""

    def _defaut_vision(self, t):
        """Raison pour laquelle /vision ne tourne pas (contrat v5). Vide si elle tourne, ou si la
        mission ne vise aucun ArUco."""
        if not self.vision_requise:
            return ""
        if self.t_vision is None:
            return "aucun /vision/etat reçu"
        if self.erreur_vision:
            return self.erreur_vision
        age = t - self.t_vision
        return f"plus de /vision/etat depuis {age:.1f} s" if age > AGE_MAX_VISION else ""

    @staticmethod
    def _plus_proche(echantillons, t, ecart_max=ECART_MAX_DATATION):
        """Échantillon le plus proche de t, s'il en est à moins de ecart_max, sinon None."""
        if not echantillons:
            return None
        t_echantillon, valeur = min(echantillons, key=lambda e: abs(e[0] - t))
        return valeur if abs(t_echantillon - t) <= ecart_max else None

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
        t = self.maintenant()
        if self.machine.etat != m.ATTENTE:
            rep.success, rep.message = False, f"mission déjà lancée ou finie ({self.machine.etat})"
        elif not self._connecte(t):
            # Sinon la demande resterait mémorisée et la mission partirait seule à la connexion
            # de MAVROS, peut-être bien plus tard.
            rep.success, rep.message = False, "MAVROS non connecté à la Pixhawk, démarrage refusé"
        elif self._defaut_vision(t):
            rep.success = False
            rep.message = f"/vision ne tourne pas ({self._defaut_vision(t)}), démarrage refusé"
        else:
            self.demarrage = True
            rep.success, rep.message = True, "démarrage demandé"
        return rep

    def _atterrir(self, _req, rep):
        # Traité ici et non au pas suivant, pour répondre ce qui a vraiment été fait. Pas de
        # concurrence avec _pas : l'exécuteur de rclpy appelle les deux dans le même fil.
        try:
            acceptee, texte, cmds = self.machine.forcer_atterrissage(self.maintenant())
            for c in cmds:
                self._executer(c)
            self._publier_etat()
        except Exception:  # noqa: BLE001 — une erreur ici ne doit pas arrêter /mission en vol
            self.get_logger().error("Erreur sur /mission/atterrir :\n" + traceback.format_exc())
            acceptee, texte = False, "erreur interne, voir le journal de /mission"
        rep.success, rep.message = acceptee, texte
        return rep

    def _reinitialiser(self, _req, rep):
        # Remet la mission en ATTENTE entre deux vols pendant les 15 min d'épreuve, sans tuer
        # MAVROS ni /vision. demarrage repasse à False : un nouvel appel à /mission/demarrer reste
        # obligatoire pour redécoller.
        try:
            acceptee, texte, cmds = self.machine.reinitialiser(self._observation())
            if acceptee:
                self.demarrage = False
                self.mesures.clear()
                self.origine_recue = False
                self.t_origine = None
            for c in cmds:
                self._executer(c)
            self._publier_etat()
        except Exception:  # noqa: BLE001 — une erreur ici ne doit pas arrêter /mission
            self.get_logger().error("Erreur sur /mission/reinitialiser :\n" + traceback.format_exc())
            acceptee, texte = False, "erreur interne, voir le journal de /mission"
        rep.success, rep.message = acceptee, texte
        return rep

    # --------------------------------------------------------------- pas

    def _connecte(self, t):
        """Pixhawk connectée selon MAVROS, et /mavros/state reçu depuis moins de perte_liaison.

        Même seuil que PERTE_LIAISON dans la machine : l'âge réel de l'état décide des deux.
        MAVROS ne publie l'état qu'au HEARTBEAT (1 Hz) : un seuil de 1 s clignotait."""
        e = self.etat_mavros
        return (e is not None and e.connected and self.t_etat_mavros is not None
                and t - self.t_etat_mavros <= self.reglages.perte_liaison)

    def _observation(self):
        t = self.maintenant()
        e = self.etat_mavros
        position = attitude = vitesse = None
        if self.pose is not None and self.t_pose is not None and t - self.t_pose <= AGE_MAX_POSE:
            pp = self.pose.pose.position
            q = self.pose.pose.orientation
            position, attitude = Vecteur(pp.x, pp.y, pp.z), (q.x, q.y, q.z, q.w)
        if (self.vitesse is not None and self.t_vitesse is not None
                and t - self.t_vitesse <= AGE_MAX_POSE):
            vitesse = self.vitesse
        hauteur = (self.hauteur_telemetre if self.t_telemetre is not None
                   and t - self.t_telemetre < 0.5 else None)
        return m.Observation(
            t=t, connecte=self._connecte(t), t_etat_mavros=self.t_etat_mavros,
            arme=bool(e.armed) if e else False,
            mode=e.mode if e else "", position=position, vitesse=vitesse,
            attitude=attitude, hauteur_telemetre=hauteur, tension_element=self.tension,
            origine_recue=self.origine_recue, demarrage=self.demarrage,
            defaut_vision=self._defaut_vision(t), mesures=dict(self.mesures))

    def _pas(self):
        # Une exception remonterait jusqu'à rclpy.spin et arrêterait /mission, en vol compris.
        # On la journalise et le pas suivant repart. Sans consigne republiée, ArduPilot arrête
        # la consigne de vitesse au bout de GUID_TIMEOUT (3 s).
        try:
            o = self._observation()
            self._demander_flux(o)
            for c in self.machine.pas(o):
                self._executer(c)
            self._publier_etat()
        except Exception:  # noqa: BLE001
            self.get_logger().error("Erreur dans le pas de mission :\n" + traceback.format_exc(),
                                    throttle_duration_sec=2.0)

    def _publier_etat(self):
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
        """Force les flux à 20 Hz au démarrage et les redemande si la cadence tombe sous 10 Hz.

        Chaque demande passe par la file de commandes de MAVROS, celle de l'armement et de la
        pince : on ne la répète qu'à bon escient.
        - Les intervalles sont perdus si la Pixhawk redémarre : on les redemande quand MAVROS
          signale la perte de la Pixhawk (connected faux), pas sur un état seulement en retard.
        - Sans GPS, aucune pose n'existe avant l'origine EKF : une pose absente n'est anormale
          qu'une fois des poses reçues, ou PERIODE_DEMANDE_FLUX après l'envoi de l'origine."""
        e = self.etat_mavros
        if e is not None and not e.connected:
            self.flux_demandes = False
            self.origine_recue = False
        if not o.connecte:
            return
        if o.t - self.t_flux < PERIODE_DEMANDE_FLUX:
            return
        cadence = self._cadence_pose(o.t)
        pose_attendue = self.pose is not None or (
            self.t_origine is not None and o.t - self.t_origine >= PERIODE_DEMANDE_FLUX)
        pose_manquante = pose_attendue and (
            self.pose is None or self.vitesse is None or cadence < CADENCE_POSE_MIN_HZ)
        if self.flux_demandes and not pose_manquante:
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
            try:
                r = f.result()
            except Exception as e:  # noqa: BLE001 — un appel en échec ne doit pas arrêter /mission
                self.get_logger().error(f"{texte} : appel en échec ({type(e).__name__} : {e})")
                return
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
            if self.t_origine is None:
                self.t_origine = self.maintenant()
        elif isinstance(c, m.ChangerMode):
            self._appeler(self.srv_mode, SetMode.Request(custom_mode=c.mode), f"mode {c.mode}")
        elif isinstance(c, m.Armer):
            self._appeler(self.srv_armement, CommandBool.Request(value=True), "armement")
        elif isinstance(c, m.Desarmer):
            self._appeler(self.srv_armement, CommandBool.Request(value=False), "désarmement")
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
        elif isinstance(c, m.DescenteAPlat):
            msg = AttitudeTarget()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.type_mask = (AttitudeTarget.IGNORE_ROLL_RATE | AttitudeTarget.IGNORE_PITCH_RATE
                             | AttitudeTarget.IGNORE_YAW_RATE)
            msg.orientation.z = math.sin(c.lacet / 2)          # ENU, comme ConsignePosition
            msg.orientation.w = math.cos(c.lacet / 2)
            msg.thrust = 0.0
            self.pub_assiette.publish(msg)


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
