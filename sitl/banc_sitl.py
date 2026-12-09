"""Banc SITL hors ROS : la machine à états de droneload_mission pilote ArduCopter SITL par
pymavlink, en imitant ce que fait le nœud /mission avec MAVROS.

La vision est simulée à partir de la vérité du simulateur (message SIMSTATE) : position et
attitude vraies, hauteur du télémètre simulé, bruit gaussien, latence, champ de 40°. L'erreur
affichée à la fin est l'écart vrai entre le point de posé et la cible, pas l'estimation de l'EKF.

Ce banc ne remplace pas l'essai avec ROS 2 et MAVROS : il valide la logique de la mission et
les conventions MAVLink (LANDING_TARGET, consignes GUIDED) sur le vrai code d'ArduPilot.

    python3 sitl/banc_sitl.py src/droneload_mission --methode A --cible 0.4 0.3
"""
import argparse, math, random, sys, time
from pymavlink import mavutil

sys.path.insert(0, sys.argv[1]); del sys.argv[1]
from droneload_mission import machine as m
from droneload_mission.geometrie import Vecteur, mesure_simulee, flu_vers_frd, angles_landing_target

R_TERRE = 6378137.0

def quat_rpy(roulis, tangage, lacet):
    cr, sr = math.cos(roulis / 2), math.sin(roulis / 2)
    cp, sp = math.cos(tangage / 2), math.sin(tangage / 2)
    cy, sy = math.cos(lacet / 2), math.sin(lacet / 2)
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)

def frd_ned_vers_enu(roll, pitch, yaw):
    return quat_rpy(roll, -pitch, math.pi / 2 - yaw)

class Banc:
    def __init__(self, a):
        self.a = a
        self.mav = mavutil.mavlink_connection(a.url, source_system=255, source_component=191)
        self.mav.wait_heartbeat(timeout=60)
        self.t = 0.0; self.t_hb = None; self.arme = False; self.mode = ""
        self.pos = self.vit = self.att = None; self.h = None; self.t_h = None
        self.origine = False; self.vrai = None; self.vrai0 = None; self.att_vraie = None
        self.mesures = []; self.textes = []
        for msg_id, hz in [(32, 20), (30, 30), (132, 20), (108, 30), (49, 1), (164, 30)]:
            self.mav.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                           msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def lire(self):
        while True:
            msg = self.mav.recv_match(blocking=False)
            if msg is None: return
            t = msg.get_type()
            if hasattr(msg, "time_boot_ms"): self.t = max(self.t, msg.time_boot_ms / 1000)
            if t == "HEARTBEAT" and msg.get_srcComponent() == 1 and msg.type != 6:
                self.t_hb = self.t
                self.arme = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = mavutil.mode_string_v10(msg)
            elif t == "LOCAL_POSITION_NED":
                self.pos = Vecteur(msg.y, msg.x, -msg.z); self.vit = Vecteur(msg.vy, msg.vx, -msg.vz)
            elif t == "ATTITUDE":
                self.att = frd_ned_vers_enu(msg.roll, msg.pitch, msg.yaw)
            elif t == "DISTANCE_SENSOR":
                self.h, self.t_h = msg.current_distance / 100, self.t
            elif t == "GPS_GLOBAL_ORIGIN":
                self.origine = True
            elif t == "SIMSTATE":
                lat, lon = msg.lat / 1e7, msg.lng / 1e7
                if self.vrai0 is None: self.vrai0 = (lat, lon)
                n = math.radians(lat - self.vrai0[0]) * R_TERRE
                e = math.radians(lon - self.vrai0[1]) * R_TERRE * math.cos(math.radians(lat))
                self.vrai = (e, n)
                self.att_vraie = frd_ned_vers_enu(msg.roll, msg.pitch, msg.yaw)
            elif t == "STATUSTEXT":
                self.textes.append((round(self.t, 1), msg.text))

    def obs(self):
        mesure = None
        dispo = [me for (td, me) in self.mesures if td <= self.t]
        if dispo: mesure = dispo[-1]
        return m.Observation(t=self.t, connecte=self.t_hb is not None and self.t - self.t_hb < 1.5,
            arme=self.arme, mode=self.mode, position=self.pos, vitesse=self.vit, attitude=self.att,
            hauteur_telemetre=self.h if self.t_h is not None and self.t - self.t_h < 0.5 else None,
            tension_element=None, origine_recue=self.origine, demarrage=True, mesure=mesure)

    def vision(self, cible):
        """Vision simulée sur la vérité : position vraie, attitude vraie, hauteur du télémètre."""
        if self.vrai is None or self.att_vraie is None or self.h is None or self.h < 0.25: return
        if random.random() < self.a.perte: return
        drone = Vecteur(self.vrai[0], self.vrai[1], self.h)
        v = mesure_simulee(cible, drone, self.att_vraie, self.a.cam)
        if v is None: return
        rayon = v - self.a.cam
        if math.atan2(rayon.norme_horizontale(), -rayon.z) > math.radians(40): return
        v = Vecteur(v.x + random.gauss(0, self.a.bruit), v.y + random.gauss(0, self.a.bruit), v.z)
        me = m.Mesure(v, self.t, self.att)
        self.mesures.append((self.t + self.a.latence, me)); self.mesures = self.mesures[-30:]
        if self.a.methode == "A":
            # Comme le plugin landing_target de MAVROS en BODY_FRD : position FRD, valide.
            f = flu_vers_frd(v); ax, ay = angles_landing_target(v)
            self.mav.mav.landing_target_send(int(self.t * 1e6), 0, 12, ax, ay, v.norme(), 0, 0,
                                             f.x, f.y, f.z, [1, 0, 0, 0], 2, 1)

    def envoyer(self, c):
        mv = self.mav.mav
        if isinstance(c, m.Journal): print(f"  {self.t:6.1f}  {c.texte}", flush=True)
        elif isinstance(c, m.DefinirOrigine):
            mv.set_gps_global_origin_send(1, int(48.85e7), int(2.29e7), 0)
        elif isinstance(c, m.ChangerMode):
            self.mav.set_mode(self.mav.mode_mapping()[c.mode])
        elif isinstance(c, m.Armer):
            mv.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        elif isinstance(c, m.Decoller):
            mv.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, c.hauteur)
        elif isinstance(c, m.ConsignePosition):
            masque = 0b0000_1001_1111_1000          # position + lacet
            mv.set_position_target_local_ned_send(0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, masque,
                c.y, c.x, -c.z, 0, 0, 0, 0, 0, 0, math.pi / 2 - c.lacet, 0)
        elif isinstance(c, m.ConsigneVitesse):
            masque = 0b0000_0101_1100_0111          # vitesse + vitesse de lacet (comme MAVROS cmd_vel)
            mv.set_position_target_local_ned_send(0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, masque,
                0, 0, 0, c.vy, c.vx, -c.vz, 0, 0, 0, 0, 0)

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--url", default="tcp:127.0.0.1:5760")
    p.add_argument("--methode", default="A"); p.add_argument("--bruit", type=float, default=0.03)
    p.add_argument("--latence", type=float, default=0.1); p.add_argument("--perte", type=float, default=0.0)
    p.add_argument("--cible", type=float, nargs=2, default=[0.4, 0.3])
    p.add_argument("--pilote_a", type=float, default=None)
    p.add_argument("--graine", type=int, default=0)
    a = p.parse_args(); a.cam = Vecteur(0.10, 0.0, -0.07); random.seed(a.graine)
    b = Banc(a)
    machine = m.Machine(m.Reglages(methode=a.methode, position_camera=a.cam))
    cible = None; t_pas = 0; t_debut = None
    while machine.etat not in m.FINAUX:
        b.lire()
        if b.vrai is not None and cible is None and b.t > 5:
            cible = Vecteur(b.vrai[0] + a.cible[0], b.vrai[1] + a.cible[1], 0.0)
        if t_debut is None: t_debut = b.t
        if b.t - t_debut > 400: print("DELAI"); break
        if b.t - t_pas >= 0.05 and cible is not None:
            t_pas = b.t
            b.vision(cible)
            if a.pilote_a is not None and machine.etat in m.EN_VOL and b.t - (machine.t_armement or b.t) > a.pilote_a:
                b.mav.set_mode(b.mav.mode_mapping()["LOITER"]); a.pilote_a = None
            for c in machine.pas(b.obs()): b.envoyer(c)
        time.sleep(0.002)
    t_fin = b.t
    while b.t - t_fin < 1.0: b.lire(); time.sleep(0.01)
    e = math.hypot(b.vrai[0] - cible.x, b.vrai[1] - cible.y)
    print(f"RESULTAT etat={machine.etat} raison={machine.raison!r} erreur_vraie={e:.3f} m")
    for t, x in b.textes[-15:]: print("   ST", t, x)

main()
