"""Simulateur cinématique minimal pour tester la machine à états hors ROS et hors SITL.

Il ne reproduit pas la dynamique du drone : il vérifie l'enchaînement des états, les
surveillances et la convergence des consignes. Le SITL reste nécessaire pour le reste.
"""

import math
import random
from dataclasses import dataclass

from droneload_mission import machine as m
from droneload_mission.geometrie import Vecteur, mesure_simulee, saturer


def quat_lacet(lacet, tangage=0.0, roulis=0.0):
    cr, sr = math.cos(roulis / 2), math.sin(roulis / 2)
    cp, sp = math.cos(tangage / 2), math.sin(tangage / 2)
    cy, sy = math.cos(lacet / 2), math.sin(lacet / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


@dataclass
class Scenario:
    cible: Vecteur = Vecteur(0.4, 0.3, 0.0)
    bruit: float = 0.03
    latence: float = 0.1
    lacet: float = 0.6
    cible_visible: bool = True
    mode_pilote_a: float = None          # instant où le pilote bascule en LOITER
    coupure_liaison_a: float = None
    tension: float = 3.9
    batterie_faible_a: float = None
    demi_champ: float = math.radians(40)
    position_camera: Vecteur = Vecteur(0.10, 0.0, -0.07)


class Simulateur:
    def __init__(self, reglages, scenario, graine=0):
        random.seed(graine)
        self.r, self.s = reglages, scenario
        self.machine = m.Machine(reglages)
        self.t = 0.0
        self.pos = Vecteur(0.0, 0.0, 0.0)
        self.vel = Vecteur(0.0, 0.0, 0.0)
        self.arme, self.mode, self.origine = False, "STABILIZE", False
        self.consigne_pos, self.consigne_vit, self.t_consigne_vit = None, None, -1e9
        self.mesures = []                 # (t_dispo, Mesure)
        self.journal = []
        self.commandes = []

    def attitude(self):
        # Inclinaison proportionnelle à la vitesse horizontale, pour exercer la correction.
        return quat_lacet(self.s.lacet, tangage=0.2 * self.vel.x, roulis=-0.2 * self.vel.y)

    def observation(self):
        connecte = not (self.s.coupure_liaison_a is not None and self.t >= self.s.coupure_liaison_a)
        dispo = [me for (td, me) in self.mesures if td <= self.t]
        tension = self.s.tension
        if self.s.batterie_faible_a is not None and self.t >= self.s.batterie_faible_a:
            tension = 3.4
        hauteur = self.pos.z if self.pos.z > 0.05 else 0.02
        return m.Observation(
            t=self.t, connecte=connecte, arme=self.arme, mode=self.mode,
            position=self.pos if self.origine else None, vitesse=self.vel,
            attitude=self.attitude(), hauteur_telemetre=hauteur, tension_element=tension,
            origine_recue=self.origine, demarrage=True, mesure=dispo[-1] if dispo else None)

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
        elif isinstance(c, m.Decoller):
            self.consigne_pos = Vecteur(self.pos.x, self.pos.y, c.hauteur)
            self.consigne_vit = None
        elif isinstance(c, m.ConsignePosition):
            self.consigne_pos, self.consigne_vit = Vecteur(c.x, c.y, c.z), None
        elif isinstance(c, m.ConsigneVitesse):
            self.consigne_vit, self.consigne_pos = Vecteur(c.vx, c.vy, c.vz), None
            self.t_consigne_vit = self.t

    def cible_vue(self):
        if not self.s.cible_visible or self.pos.z < 0.25:
            return None
        v = mesure_simulee(self.s.cible, self.pos, self.attitude(), self.s.position_camera)
        if v is None:
            return None
        rayon = v - self.s.position_camera
        if math.atan2(rayon.norme_horizontale(), -rayon.z) > self.s.demi_champ:
            return None
        return Vecteur(v.x + random.gauss(0, self.s.bruit), v.y + random.gauss(0, self.s.bruit), v.z)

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
            if self.r.methode == "A":
                # Émulation grossière du Precision Landing : rejoint la dernière cible vue.
                dispo = [me for (td, me) in self.mesures if td <= self.t and self.t - me.t_capture < 1.0]
                if dispo:
                    from droneload_mission.geometrie import ecart_horizontal_enu
                    ex, ey = ecart_horizontal_enu(dispo[-1].ecart_flu, dispo[-1].attitude,
                                                  self.s.position_camera)
                    vx, vy = saturer(0.8 * ex, 0.8 * ey, 0.5)
            voulu = Vecteur(vx, vy, -0.5 if self.pos.z > 1.0 else -0.3)
        else:                                 # mode du pilote : on s'arrête
            voulu = Vecteur(0, 0, 0)
        # Réponse du premier ordre, constante de temps 0,3 s.
        a = min(1.0, dt / 0.3)
        self.vel = self.vel + (voulu - self.vel) * a
        self.pos = self.pos + self.vel * dt
        if self.pos.z <= 0.0:
            self.pos = Vecteur(self.pos.x, self.pos.y, 0.0)
            if self.mode == "LAND" or self.vel.z < 0:
                self.arme = False

    def executer(self, duree=200.0, dt=0.05):
        while self.t < duree and self.machine.etat not in m.FINAUX:
            if self.s.mode_pilote_a is not None and self.t >= self.s.mode_pilote_a and self.arme:
                self.mode = "LOITER"
            v = self.cible_vue()
            if v is not None:
                self.mesures.append((self.t + self.s.latence, m.Mesure(v, self.t, self.attitude())))
                self.mesures = self.mesures[-20:]
            for c in self.machine.pas(self.observation()):
                self.appliquer(c)
            self.dynamique(dt)
            self.t += dt
        return self

    def erreur_pose(self):
        return math.hypot(self.pos.x - self.s.cible.x, self.pos.y - self.s.cible.y)
