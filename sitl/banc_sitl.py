"""Banc SITL hors ROS : la machine à états de droneload_mission pilote ArduCopter SITL par
pymavlink, en imitant ce que fait le nœud /mission avec MAVROS.

La vision est simulée à partir de la vérité du simulateur (message SIMSTATE) : position et
attitude vraies, hauteur du télémètre simulé, bruit gaussien, latence, champ rectangulaire du
Camera Module 3 Wide (102° × 67°). La pose de la caméra, la rotation de l'image
(`rotation_image_deg`, +90° sur le drone réel) et les gains de la machine à états sont lus dans
`config/mission.yaml`, afin que le banc reproduise la configuration embarquée. Les erreurs
affichées à la fin sont des écarts vrais, pas l'estimation de l'EKF.

Le largage passe par MAV_CMD_DO_GRIPPER, comme sur le drone. Le banc lit l'accusé de réception
et la sortie SERVO5 (SERVO_OUTPUT_RAW) pour vérifier que le servo a bien bougé.

Ce banc ne remplace pas l'essai avec ROS 2 et MAVROS : il valide la logique de la mission et
les conventions MAVLink (LANDING_TARGET, consignes GUIDED, pince) sur le vrai code d'ArduPilot.

    python3 sitl/banc_sitl.py src/droneload_mission --mission 1 --aruco 0 1.5 0.0
    python3 sitl/banc_sitl.py src/droneload_mission --mission 2 --aruco 1 1.2 -0.3 --aruco 0 1.8 0.4
    python3 sitl/banc_sitl.py src/droneload_mission --mission 3
    python3 sitl/banc_sitl.py src/droneload_mission --mission 4 --aruco 0 0 0

`--aruco ID AVANT DROITE` : en mètres depuis le point de décollage, au cap de décollage.
"""
import argparse
import math
import pathlib
import random
import sys
import time

R_TERRE = 6378137.0


def quat_rpy(roulis, tangage, lacet):
    cr, sr = math.cos(roulis / 2), math.sin(roulis / 2)
    cp, sp = math.cos(tangage / 2), math.sin(tangage / 2)
    cy, sy = math.cos(lacet / 2), math.sin(lacet / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def frd_ned_vers_enu(roll, pitch, yaw):
    return quat_rpy(roll, -pitch, math.pi / 2 - yaw)


def charger_configuration_banc(chemin_yaml, rotation_image_deg=None):
    """Charge `Reglages` et la géométrie caméra de `chemin_yaml` (`mission.yaml`)."""
    from droneload_mission.parametres import charger_parametres, reglages_depuis_dict
    p_vision = charger_parametres(chemin_yaml, "vision")
    p_mission = charger_parametres(chemin_yaml, "mission")
    reglages = reglages_depuis_dict(p_mission)
    demi_largeur = float(p_vision.get("champ_horizontal_deg", 102.0)) / 2.0
    demi_hauteur = float(p_vision.get("champ_vertical_deg", 67.0)) / 2.0
    rotation = (float(p_vision.get("rotation_image_deg", 0.0))
                if rotation_image_deg is None else float(rotation_image_deg))
    return reglages, demi_largeur, demi_hauteur, rotation


class Banc:
    def __init__(self, a):
        from pymavlink import mavutil
        self._mavutil = mavutil
        self.a = a
        self.mav = mavutil.mavlink_connection(a.url, source_system=255, source_component=191)
        self.mav.wait_heartbeat(timeout=60)
        self.t = 0.0
        self.t_hb = None
        self.arme = False
        self.mode = ""
        self.pos = self.vit = self.att = None
        self.h = self.t_h = None
        self.origine = False
        self.vrai = self.vrai0 = self.att_vraie = None
        self.lacet_vrai = None
        self.mesures = []
        self.textes = []
        self.servo5 = None
        self.acks_pince = []
        self.largages = []              # (position vraie, hauteur, pwm SERVO5 0,5 s après)
        self.id_suivi = None
        for msg_id, hz in [(32, 20), (30, 30), (132, 20), (108, 30), (49, 1), (164, 30), (36, 10)]:
            self.mav.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                           msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def lire(self):
        from droneload_mission.geometrie import Vecteur
        mavutil = self._mavutil
        while True:
            msg = self.mav.recv_match(blocking=False)
            if msg is None:
                return
            t = msg.get_type()
            if hasattr(msg, "time_boot_ms"):
                self.t = max(self.t, msg.time_boot_ms / 1000)
            if t == "HEARTBEAT" and msg.get_srcComponent() == 1 and msg.type != 6:
                self.t_hb = self.t
                self.arme = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = mavutil.mode_string_v10(msg)
            elif t == "LOCAL_POSITION_NED":
                self.pos = Vecteur(msg.y, msg.x, -msg.z)
                self.vit = Vecteur(msg.vy, msg.vx, -msg.vz)
            elif t == "ATTITUDE":
                self.att = frd_ned_vers_enu(msg.roll, msg.pitch, msg.yaw)
            elif t == "DISTANCE_SENSOR":
                self.h, self.t_h = msg.current_distance / 100, self.t
            elif t == "GPS_GLOBAL_ORIGIN":
                self.origine = True
            elif t == "SIMSTATE":
                lat, lon = msg.lat / 1e7, msg.lng / 1e7
                if self.vrai0 is None:
                    self.vrai0 = (lat, lon)
                n = math.radians(lat - self.vrai0[0]) * R_TERRE
                e = math.radians(lon - self.vrai0[1]) * R_TERRE * math.cos(math.radians(lat))
                self.vrai = (e, n)
                self.att_vraie = frd_ned_vers_enu(msg.roll, msg.pitch, msg.yaw)
                self.lacet_vrai = math.pi / 2 - msg.yaw
            elif t == "SERVO_OUTPUT_RAW":
                self.servo5 = msg.servo5_raw
            elif t == "COMMAND_ACK" and msg.command == 211:
                self.acks_pince.append(msg.result)
            elif t == "STATUSTEXT":
                self.textes.append((round(self.t, 1), msg.text))

    def obs(self):
        from droneload_mission import machine as m
        mesures = {}
        for td, i, me in self.mesures:
            if td <= self.t:
                mesures[i] = me
        return m.Observation(
            t=self.t, connecte=self.t_hb is not None and self.t - self.t_hb < 1.5,
            t_etat_mavros=self.t_hb,      # comme /mission : PERTE_LIAISON datée du dernier HEARTBEAT
            arme=self.arme, mode=self.mode, position=self.pos, vitesse=self.vit,
            attitude=self.att,
            hauteur_telemetre=self.h if self.t_h is not None and self.t - self.t_h < 0.5 else None,
            tension_element=None, origine_recue=self.origine, demarrage=True, mesures=mesures)

    def vision(self, aruco):
        """Vision simulée sur la vérité : position vraie, attitude vraie, hauteur du télémètre."""
        from droneload_mission import machine as m
        from droneload_mission.geometrie import (Vecteur, angles_landing_target, dans_le_champ,
                                                 flu_vers_frd, mesure_simulee)
        if self.vrai is None or self.att_vraie is None or self.h is None or self.h < 0.25:
            return
        drone = Vecteur(self.vrai[0], self.vrai[1], self.h)
        for i, cible in aruco.items():
            if random.random() < self.a.perte:
                continue
            v = mesure_simulee(cible, drone, self.att_vraie, self.a.cam)
            if v is None or not dans_le_champ(
                    v - self.a.cam, self.a.demi_largeur, self.a.demi_hauteur,
                    self.a.rotation_image):
                continue
            v = Vecteur(v.x + random.gauss(0, self.a.bruit), v.y + random.gauss(0, self.a.bruit), v.z)
            self.mesures.append((self.t + self.a.latence, i, m.Mesure(v, self.t, self.att)))
            if i == self.id_suivi:
                # Comme le plugin landing_target de MAVROS en BODY_FRD : position FRD, valide.
                f = flu_vers_frd(v)
                ax, ay = angles_landing_target(v)
                self.mav.mav.landing_target_send(int(self.t * 1e6), 0, 12, ax, ay, v.norme(), 0, 0,
                                                 f.x, f.y, f.z, [1, 0, 0, 0], 2, 1)
        self.mesures = self.mesures[-60:]

    def envoyer(self, c):
        from droneload_mission import machine as m
        mavutil = self._mavutil
        mv = self.mav.mav
        if isinstance(c, m.Journal):
            print(f"  {self.t:6.1f}  {c.texte}", flush=True)
        elif isinstance(c, m.DefinirOrigine):
            mv.set_gps_global_origin_send(1, int(48.85e7), int(2.29e7), 0)
        elif isinstance(c, m.ChangerMode):
            self.mav.set_mode(self.mav.mode_mapping()[c.mode])
        elif isinstance(c, m.Armer):
            mv.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                 1, 0, 0, 0, 0, 0, 0)
        elif isinstance(c, m.Desarmer):
            mv.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                 0, 0, 0, 0, 0, 0, 0)
        elif isinstance(c, m.Decoller):
            mv.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
                                 0, 0, 0, 0, 0, 0, c.hauteur)
        elif isinstance(c, m.Pince):
            # Même message que /mavros/cmd/command : COMMAND_LONG, param2 = 0 libère, 1 serre.
            mv.command_long_send(1, 1, 211, 0, 1, 0 if c.lacher else 1, 0, 0, 0, 0, 0)
            if c.lacher:
                self.largages.append([self.vrai, self.h, None, self.t])
        elif isinstance(c, m.SuivreCible):
            self.id_suivi = c.ident
        elif isinstance(c, m.ConsignePosition):
            masque = 0b0000_1001_1111_1000          # position + lacet
            mv.set_position_target_local_ned_send(
                0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, masque,
                c.y, c.x, -c.z, 0, 0, 0, 0, 0, 0, math.pi / 2 - c.lacet, 0)
        elif isinstance(c, m.ConsigneVitesse):
            masque = 0b0000_0101_1100_0111          # vitesse + vitesse de lacet nulle (cmd_vel)
            mv.set_position_target_local_ned_send(
                0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, masque,
                0, 0, 0, c.vy, c.vx, -c.vz, 0, 0, 0, 0, 0)
        elif isinstance(c, m.DescenteAPlat):
            lacet = math.pi / 2 - c.lacet           # ENU → NED ; type_mask 7 : vitesses ignorées
            mv.set_attitude_target_send(0, 1, 1, 7, [math.cos(lacet / 2), 0, 0,
                                                     math.sin(lacet / 2)], 0, 0, 0, 0.0)
        else:
            raise TypeError(f"commande non traduite par le banc : {c}")


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("paquet", help="chemin vers src/droneload_mission")
    p.add_argument("--reglages", type=pathlib.Path, default=None,
                   help="fichier YAML de mission (défaut : <paquet>/config/mission.yaml)")
    p.add_argument("--rotation-image", type=float, default=None,
                   help="surcharge de rotation_image_deg (défaut : valeur de mission.yaml)")
    p.add_argument("--url", default="tcp:127.0.0.1:5760")
    p.add_argument("--mission", type=int, default=1)
    p.add_argument("--methode", default="A", help="méthode de posé, A ou B")
    p.add_argument("--aruco", type=float, nargs=3, action="append", metavar=("ID", "AVANT", "DROITE"))
    p.add_argument("--bruit", type=float, default=0.03)
    p.add_argument("--latence", type=float, default=0.1)
    p.add_argument("--perte", type=float, default=0.0, help="proportion d'images sans détection")
    p.add_argument("--pilote_a", type=float, default=None,
                   help="le pilote passe en LOITER N s après l'armement")
    p.add_argument("--graine", type=int, default=0)
    a = p.parse_args(argv)

    paquet_dir = pathlib.Path(a.paquet).resolve()
    if str(paquet_dir) not in sys.path:
        sys.path.insert(0, str(paquet_dir))
    from droneload_mission import machine as m
    from droneload_mission.geometrie import Vecteur

    chemin_yaml = a.reglages if a.reglages is not None else paquet_dir / "config" / "mission.yaml"
    reglages, a.demi_largeur, a.demi_hauteur, a.rotation_image = charger_configuration_banc(
        chemin_yaml, a.rotation_image)
    a.cam = reglages.position_camera
    random.seed(a.graine)
    if not a.aruco:
        a.aruco = {1: [[0, 1.5, 0.0]], 2: [[1, 1.2, -0.3], [0, 1.8, 0.4]],
                   3: [[0, 1.5, 0.0]], 4: [[0, 0.0, 0.0]]}[a.mission]
    b = Banc(a)
    machine = m.Machine(reglages, m.plan_mission(a.mission, a.methode))
    aruco = None
    depart = None
    t_pas = 0
    t_debut = None
    while machine.etat not in m.FINAUX:
        b.lire()
        if b.vrai is not None and b.lacet_vrai is not None and aruco is None and b.t > 5:
            c, s = math.cos(b.lacet_vrai), math.sin(b.lacet_vrai)
            aruco = {int(i): Vecteur(b.vrai[0] + av * c + dr * s, b.vrai[1] + av * s - dr * c, 0.0)
                     for i, av, dr in a.aruco}
            depart = b.vrai
        if t_debut is None:
            t_debut = b.t
        if b.t - t_debut > 500:
            print("DELAI")
            break
        for lg in b.largages:
            if lg[2] is None and b.t - lg[3] >= 0.5:
                lg[2] = b.servo5
        if b.t - t_pas >= 0.05 and aruco is not None:
            t_pas = b.t
            b.vision(aruco)
            if (a.pilote_a is not None and machine.t_armement is not None
                    and b.t - machine.t_armement > a.pilote_a):
                b.mav.set_mode(b.mav.mode_mapping()["LOITER"])
                a.pilote_a = None
            for c in machine.pas(b.obs()):
                b.envoyer(c)
        time.sleep(0.002)
    t_fin = b.t
    while b.t - t_fin < 1.0:
        b.lire()
        time.sleep(0.01)

    def erreur(point, ident):
        return math.hypot(point[0] - aruco[ident].x, point[1] - aruco[ident].y)

    ligne = f"RESULTAT mission={a.mission} etat={machine.etat} reussie={machine.reussie} " \
            f"raison={machine.raison!r} pose_sur_0={erreur(b.vrai, 0):.3f} m" \
            f" pose_au_depart={math.hypot(b.vrai[0] - depart[0], b.vrai[1] - depart[1]):.3f} m"
    for pos, h, pwm, _ in b.largages:
        ligne += f" largage_sur_1={erreur(pos, 1):.3f} m h={h:.2f} m servo5={pwm}"
    ligne += f" acks_pince={b.acks_pince}"
    print(ligne)
    for t, x in b.textes[-12:]:
        print("   ST", t, x)


if __name__ == "__main__":
    main()

