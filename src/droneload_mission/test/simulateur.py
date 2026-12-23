"""Simulateur cinématique minimal pour tester la machine à états hors ROS et hors SITL.

Il ne reproduit pas la dynamique du drone : il vérifie l'enchaînement des états, les
surveillances et la convergence des consignes. Le SITL reste nécessaire pour le reste.
Les ArUco sont donnés en (avant, droite) depuis le point de décollage, au cap de décollage.
"""

import math
import random
from dataclasses import dataclass, field

from droneload_mission import machine as m
from droneload_mission.geometrie import (Vecteur, dans_le_champ, ecart_horizontal_enu,
                                         mesure_simulee, saturer)


def quat_lacet(lacet, tangage=0.0, roulis=0.0):
    cr, sr = math.cos(roulis / 2), math.sin(roulis / 2)
    cp, sp = math.cos(tangage / 2), math.sin(tangage / 2)
    cy, sy = math.cos(lacet / 2), math.sin(lacet / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


@dataclass
class Scenario:
    aruco: dict = field(default_factory=lambda: {0: (1.5, 0.0)})   # id → (avant, droite)
    bruit: float = 0.03
    latence: float = 0.1
    lacet: float = 0.6
    visibles: bool = True
    mode_pilote_a: float = None          # instant où le pilote bascule en LOITER
    coupure_liaison_a: float = None
    tension: float = 3.9
    batterie_faible_a: float = None
    position_camera: Vecteur = Vecteur(0.10, 0.0, -0.07)
    rotation_image_deg: float = 0.0      # montage réel de la caméra : 90 sur le drone
    erreur_rotation_deg: float = 0.0     # erreur du réglage rotation_image_deg de /vision
    ekf_fige_en: str = None              # position EKF figée, vitesse nulle, dès cet état (log 74)


class Simulateur:
    def __init__(self, reglages, plan, scenario, graine=0):
        random.seed(graine)
        self.r, self.s, self.plan = reglages, scenario, plan
        self.machine = m.Machine(reglages, plan)
        self.t = 0.0
        self.pos = Vecteur(0.0, 0.0, 0.0)
        self.vel = Vecteur(0.0, 0.0, 0.0)
        self.arme, self.mode, self.origine = False, "STABILIZE", False
        self.consigne_pos, self.consigne_vit, self.t_consigne_vit = None, None, -1e9
        self.mesures = []                 # (t_dispo, id, Mesure)
        self.journal = []
        self.commandes = []
        self.id_suivi = None
        self.pince_serree = False
        self.largages = []                # position (x, y) au moment du largage
        self.pos_figee = None
        self.incline = Vecteur(0.0, 0.0, 0.0)     # EKF figé : déplacement demandé et jamais vu
        self.t_a_plat = -1e9
        c, s = math.cos(scenario.lacet), math.sin(scenario.lacet)
        self.aruco = {i: Vecteur(a * c + d * s, a * s - d * c, 0.0)
                      for i, (a, d) in scenario.aruco.items()}

    def attitude(self):
        # Inclinaison proportionnelle à la vitesse horizontale, pour exercer la correction.
        c, s = math.cos(self.s.lacet), math.sin(self.s.lacet)
        avant = self.vel.x * c + self.vel.y * s
        gauche = -self.vel.x * s + self.vel.y * c
        return quat_lacet(self.s.lacet, tangage=0.2 * avant, roulis=-0.2 * gauche)

    def position_ekf(self):
        """Position annoncée par la Pixhawk."""
        if self.machine.etat == self.s.ekf_fige_en and self.pos_figee is None:
            self.pos_figee = self.pos
        if not self.origine:
            return None
        if self.pos_figee is not None:
            return Vecteur(self.pos_figee.x, self.pos_figee.y, self.pos.z)
        return self.pos

    def observation(self):
        connecte = not (self.s.coupure_liaison_a is not None and self.t >= self.s.coupure_liaison_a)
        mesures = {}
        for td, i, me in self.mesures:
            if td <= self.t:
                mesures[i] = me
        tension = self.s.tension
        if self.s.batterie_faible_a is not None and self.t >= self.s.batterie_faible_a:
            tension = 3.4
        hauteur = self.pos.z if self.pos.z > 0.05 else 0.02
        return m.Observation(
            t=self.t, connecte=connecte, arme=self.arme, mode=self.mode,
            position=self.position_ekf(),
            vitesse=self.vel if self.pos_figee is None else Vecteur(0.0, 0.0, self.vel.z),
            attitude=self.attitude(), hauteur_telemetre=hauteur, tension_element=tension,
            origine_recue=self.origine, demarrage=True, mesures=mesures)

    def appliquer(self, c):
        self.commandes.append((self.t, c))
        if isinstance(c, m.Journal):
            self.journal.append((round(self.t, 2), c.texte))
        elif isinstance(c, m.DefinirOrigine):
            self.origine = True
        elif isinstance(c, m.ChangerMode):
            if c.mode == "GUIDED" and not self.origine:
                return                       # refusé sans position, comme ArduPilot
            self.mode = c.mode
        elif isinstance(c, m.Armer):
            if self.mode == "GUIDED":
                self.arme = True
        elif isinstance(c, m.Desarmer):
            if self.pos.z <= 0.05:           # refusé hors du sol, comme ArduPilot (land_complete)
                self.arme = False
        elif isinstance(c, m.Decoller):
            self.consigne_pos = Vecteur(self.pos.x, self.pos.y, c.hauteur)
            self.consigne_vit = None
        elif isinstance(c, m.ConsignePosition):
            self.consigne_pos, self.consigne_vit = Vecteur(c.x, c.y, c.z), None
        elif isinstance(c, m.ConsigneVitesse):
            self.consigne_vit, self.consigne_pos = Vecteur(c.vx, c.vy, c.vz), None
            self.t_consigne_vit = self.t
        elif isinstance(c, m.DescenteAPlat):
            self.consigne_vit = self.consigne_pos = None
            self.t_a_plat = self.t
        elif isinstance(c, m.Pince):
            if c.lacher:
                self.largages.append((self.pos.x, self.pos.y, self.pos.z))
                self.pince_serree = False
            else:
                self.pince_serree = True
        elif isinstance(c, m.SuivreCible):
            self.id_suivi = c.ident

    def vues(self):
        if not self.s.visibles or self.pos.z < 0.25:
            return {}
        resultat = {}
        for i, cible in self.aruco.items():
            v = mesure_simulee(cible, self.pos, self.attitude(), self.s.position_camera)
            if v is None or not dans_le_champ(v - self.s.position_camera, 51, 33.5,
                                              self.s.rotation_image_deg):
                continue
            v = self._rayon_mal_tourne(v)
            resultat[i] = Vecteur(v.x + random.gauss(0, self.s.bruit),
                                  v.y + random.gauss(0, self.s.bruit), v.z)
        return resultat

    def _rayon_mal_tourne(self, v):
        """Ce que publierait /vision avec `erreur_rotation_deg` en trop dans rotation_image_deg."""
        a, camera = math.radians(self.s.erreur_rotation_deg), self.s.position_camera
        r = v - camera
        return camera + Vecteur(r.x * math.cos(a) + r.y * math.sin(a),
                                r.y * math.cos(a) - r.x * math.sin(a), r.z)

    def dynamique(self, dt):
        if not self.arme:
            self.vel = Vecteur(0, 0, 0)
            return
        if self.mode == "GUIDED":
            if self.consigne_vit is not None and self.t - self.t_consigne_vit < 3.0:
                voulu = self.consigne_vit
            elif self.consigne_pos is not None:
                e = self.consigne_pos - self.pos
                vx, vy = saturer(1.0 * e.x, 1.0 * e.y, 0.5)
                voulu = Vecteur(vx, vy, max(-0.5, min(0.5, 1.0 * e.z)))
            else:
                voulu = Vecteur(0, 0, 0)
        elif self.mode == "LAND":
            vx = vy = 0.0
            # Émulation grossière du precision landing : rejoint la dernière mesure relayée.
            dispo = [me for (td, i, me) in self.mesures
                     if i == self.id_suivi and td <= self.t and self.t - me.t_capture < 1.0]
            if dispo:
                ex, ey = ecart_horizontal_enu(dispo[-1].ecart_flu, dispo[-1].attitude,
                                              self.s.position_camera)
                vx, vy = saturer(0.8 * ex, 0.8 * ey, 0.5)
            voulu = Vecteur(vx, vy, -0.5 if self.pos.z > 1.0 else -0.3)
        else:                                 # mode du pilote : on s'arrête
            voulu = Vecteur(0, 0, 0)
        a = min(1.0, dt / 0.3)                # premier ordre, constante de temps 0,3 s
        v = self.vel + (voulu - self.vel) * a
        if self.mode == "GUIDED" and self.t - self.t_a_plat < 3.0:
            v = Vecteur(self.vel.x, self.vel.y, self.vel.z + (-0.5 - self.vel.z) * a)
        elif self.pos_figee is not None and self.mode in ("GUIDED", "LAND"):
            # L'EKF voit une vitesse nulle : l'intégrateur d'ArduPilot incline de plus en plus le
            # drone, et LAND garde l'inclinaison. 0,5 m/s² par mètre demandé et non vu : calé sur
            # un vol SITL au flux nul (1,3 m/s après 4 s de consigne à 0,3 m/s, 22/12).
            self.incline = self.incline + Vecteur(voulu.x, voulu.y, 0.0) * dt
            v = Vecteur(self.vel.x + 0.5 * self.incline.x * dt,
                        self.vel.y + 0.5 * self.incline.y * dt, v.z)
        self.vel = v
        self.pos = self.pos + self.vel * dt
        if self.pos.z <= 0.0:
            self.pos = Vecteur(self.pos.x, self.pos.y, 0.0)
            if self.mode == "LAND":          # en GUIDED, ArduPilot attend l'ordre de désarmer
                self.arme = False

    def executer(self, duree=300.0, dt=0.05):
        while self.t < duree and self.machine.etat not in m.FINAUX:
            if self.s.mode_pilote_a is not None and self.t >= self.s.mode_pilote_a and self.arme:
                self.mode = "LOITER"
            for i, v in self.vues().items():
                # Attitude et position à la capture, comme mission_node (_attitude_a, _position_a).
                self.mesures.append((self.t + self.s.latence, i,
                                     m.Mesure(v, self.t, self.attitude(), self.position_ekf())))
            self.mesures = self.mesures[-40:]
            for c in self.machine.pas(self.observation()):
                self.appliquer(c)
            self.dynamique(dt)
            self.t += dt
        return self

    def erreur(self, ident, point=None):
        x, y = (self.pos.x, self.pos.y) if point is None else point[:2]
        return math.hypot(x - self.aruco[ident].x, y - self.aruco[ident].y)
