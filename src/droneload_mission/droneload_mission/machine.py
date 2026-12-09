"""Machine à états de la mission « centrage et atterrissage sur l'ArUco », sans ROS.

La machine reçoit une `Observation` à chaque pas et rend une liste de commandes. Elle n'appelle
rien elle-même : le nœud ROS (`mission_node.py`) traduit les commandes en appels MAVROS. Ce
découpage permet de la tester hors ROS et hors simulateur.

Séquence nominale :

    ATTENTE → ORIGINE → GUIDED → ARMEMENT → DECOLLAGE → RECHERCHE → CENTRAGE
            → DESCENTE (méthode B seulement) → ATTERRISSAGE → TERMINEE

Méthode A (Precision Landing) : dès que la cible est confirmée, la mission passe en LAND. C'est
ArduPilot qui centre et pose, à partir des messages LANDING_TARGET que le nœud envoie.
Méthode B (centrage maison) : la mission centre en GUIDED par consignes de vitesse, descend en
restant centrée, puis passe en LAND sous `hauteur_finale`.

États finaux d'erreur : REPRISE_MANUELLE (le pilote a changé de mode), PERTE_LIAISON, ECHEC.
Dans ces états, la machine n'envoie plus aucune commande.
"""

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from .geometrie import Vecteur, ecart_horizontal_enu, lacet_quaternion, saturer

# ------------------------------------------------------------------ états

ATTENTE = "ATTENTE"
ORIGINE = "ORIGINE"
GUIDED = "GUIDED"
ARMEMENT = "ARMEMENT"
DECOLLAGE = "DECOLLAGE"
RECHERCHE = "RECHERCHE"
CENTRAGE = "CENTRAGE"
DESCENTE = "DESCENTE"
ATTERRISSAGE = "ATTERRISSAGE"
TERMINEE = "TERMINEE"
REPRISE_MANUELLE = "REPRISE_MANUELLE"
PERTE_LIAISON = "PERTE_LIAISON"
ECHEC = "ECHEC"

FINAUX = {TERMINEE, REPRISE_MANUELLE, PERTE_LIAISON, ECHEC}
EN_VOL = {DECOLLAGE, RECHERCHE, CENTRAGE, DESCENTE, ATTERRISSAGE}


# ------------------------------------------------------------- commandes

@dataclass(frozen=True)
class DefinirOrigine:
    """SET_GPS_GLOBAL_ORIGIN. Les coordonnées n'ont pas d'importance sans GPS."""


@dataclass(frozen=True)
class ChangerMode:
    mode: str


@dataclass(frozen=True)
class Armer:
    pass


@dataclass(frozen=True)
class Decoller:
    hauteur: float


@dataclass(frozen=True)
class ConsignePosition:
    """Position locale ENU et lacet (rad), comme /mavros/setpoint_position/local."""
    x: float
    y: float
    z: float
    lacet: float


@dataclass(frozen=True)
class ConsigneVitesse:
    """Vitesse locale ENU en m/s, comme /mavros/setpoint_velocity/cmd_vel. Lacet tenu."""
    vx: float
    vy: float
    vz: float


@dataclass(frozen=True)
class Journal:
    texte: str


# ------------------------------------------------------- entrées, réglages

@dataclass(frozen=True)
class Mesure:
    """Une sortie de /vision/cible, avec l'attitude du drone à l'instant de la capture."""
    ecart_flu: Vecteur
    t_capture: float
    attitude: Optional[Tuple[float, float, float, float]] = None


@dataclass
class Observation:
    t: float                                  # temps du nœud, en secondes
    connecte: bool = False                    # /mavros/state reçu récemment et connected
    arme: bool = False
    mode: str = ""
    position: Optional[Vecteur] = None        # ENU local
    vitesse: Optional[Vecteur] = None         # ENU local
    attitude: Optional[Tuple[float, float, float, float]] = None
    hauteur_telemetre: Optional[float] = None
    tension_element: Optional[float] = None   # V par élément, None si inconnue
    origine_recue: bool = False               # GPS_GLOBAL_ORIGIN renvoyé par la Pixhawk
    demarrage: bool = False                   # ordre de l'opérateur
    mesure: Optional[Mesure] = None           # dernière mesure de la vision, None si aucune


@dataclass
class Reglages:
    methode: str = "A"                 # "A" Precision Landing, "B" centrage en GUIDED
    hauteur_vol: float = 1.2           # m, hauteur de recherche et de centrage
    duree_confirmation: float = 0.5    # s de cible vue sans trou avant de centrer
    perte_cible: float = 0.5           # s sans message = cible perdue (contrat /vision/cible)
    retour_recherche: float = 3.0      # s de cible perdue avant de revenir en RECHERCHE
    duree_recherche_max: float = 30.0  # s, au-delà : atterrissage simple sur place
    duree_mission_max: float = 240.0   # s après l'armement, au-delà : atterrissage
    # méthode B
    gain_xy: float = 0.8               # (m/s) par m d'écart
    vitesse_xy_max: float = 0.3        # m/s
    gain_z: float = 1.0                # (m/s) par m d'écart de hauteur
    vitesse_z_max: float = 0.3         # m/s
    zone_morte: float = 0.03           # m, écart en dessous duquel on ne corrige plus
    ecart_max: float = 0.10            # m, critère de centrage
    vitesse_max: float = 0.15          # m/s, critère de centrage
    duree_stable: float = 1.0          # s
    vitesse_descente: float = 0.25     # m/s
    hauteur_finale: float = 0.40       # m, sous laquelle on passe en LAND
    position_camera: Vecteur = field(default_factory=lambda: Vecteur(0.0, 0.0, 0.0))
    # sécurité
    tension_atterrissage: float = 3.5  # V par élément, 0 pour désactiver
    perte_liaison: float = 2.0         # s sans état MAVROS
    # répétition des demandes à la Pixhawk
    periode_demande: float = 2.0       # s
    delai_origine: float = 30.0        # s
    delai_mode: float = 15.0           # s
    delai_armement: float = 30.0       # s
    delai_decollage: float = 20.0      # s


# ---------------------------------------------------------------- machine

class Machine:
    def __init__(self, reglages: Reglages):
        self.r = reglages
        if self.r.methode not in ("A", "B"):
            raise ValueError("methode doit valoir A ou B")
        self.etat = ATTENTE
        self.t_etat = 0.0
        self.t_demande = -1e9
        self.t_armement = None
        self.sol = None                 # z local au sol, relevé à l'armement
        self.tenue = None               # consigne de position tenue en RECHERCHE
        self.t_vue_depuis = None        # début de la série de mesures sans trou
        self.t_stable_depuis = None
        self.t_derniere_liaison = None
        self.raison = ""

    # ---------------------------------------------------------- outils

    def _passer(self, etat, t, cmds, raison=""):
        cmds.append(Journal(f"{self.etat} → {etat}" + (f" : {raison}" if raison else "")))
        self.etat, self.t_etat, self.t_demande = etat, t, -1e9
        self.t_stable_depuis = None
        if etat in FINAUX:
            self.raison = raison

    def _relancer(self, t):
        """Vrai quand il est temps de répéter une demande à la Pixhawk."""
        if t - self.t_demande >= self.r.periode_demande:
            self.t_demande = t
            return True
        return False

    def hauteur(self, o: Observation):
        if o.hauteur_telemetre is not None:
            return o.hauteur_telemetre
        if o.position is not None and self.sol is not None:
            return o.position.z - self.sol
        return None

    def cible_fraiche(self, o: Observation):
        return o.mesure is not None and o.t - o.mesure.t_capture <= self.r.perte_cible

    def ecart(self, o: Observation):
        """Écart horizontal ENU cible − drone, corrigé de l'attitude à la capture."""
        attitude = o.mesure.attitude or o.attitude
        if attitude is None:
            return None
        try:
            return ecart_horizontal_enu(o.mesure.ecart_flu, attitude, self.r.position_camera)
        except ValueError:
            return None

    def _tenir_hauteur(self, o):
        h = self.hauteur(o)
        if h is None:
            return 0.0
        vz = self.r.gain_z * (self.r.hauteur_vol - h)
        return max(-self.r.vitesse_z_max, min(self.r.vitesse_z_max, vz))

    def _modes_attendus(self):
        if self.etat in (DECOLLAGE, RECHERCHE, DESCENTE):
            return {"GUIDED"}
        if self.etat == CENTRAGE:
            return {"GUIDED", "LAND"} if self.r.methode == "A" else {"GUIDED"}
        if self.etat == ATTERRISSAGE:
            return {"GUIDED", "LAND"}
        return None

    # ------------------------------------------------------------- pas

    def pas(self, o: Observation) -> List[object]:
        cmds: List[object] = []
        if self.etat in FINAUX:
            return cmds

        if o.connecte:
            self.t_derniere_liaison = o.t

        # Suivi de la cible, commun à tous les états.
        if self.cible_fraiche(o):
            if self.t_vue_depuis is None:
                self.t_vue_depuis = o.mesure.t_capture
        else:
            self.t_vue_depuis = None

        # --- surveillances, une fois armé par la mission
        if self.t_armement is not None:
            if (self.t_derniere_liaison is None
                    or o.t - self.t_derniere_liaison > self.r.perte_liaison):
                self._passer(PERTE_LIAISON, o.t, cmds,
                             "plus d'état MAVROS : la Pixhawk tient sa dernière consigne, "
                             "le pilote reprend la main")
                return cmds
            if not o.connecte:
                return cmds          # trou court : on attend sans rien commander
            if not o.arme:
                if self.etat in (ATTERRISSAGE, CENTRAGE, DESCENTE) and self._pose(o):
                    self._passer(TERMINEE, o.t, cmds, "posé et désarmé")
                else:
                    self._passer(ECHEC, o.t, cmds, "désarmé en vol")
                return cmds
            attendus = self._modes_attendus()
            if attendus is not None and o.mode not in attendus:
                self._passer(REPRISE_MANUELLE, o.t, cmds, f"mode {o.mode} imposé de l'extérieur")
                return cmds
            if (o.tension_element is not None and self.r.tension_atterrissage > 0
                    and o.tension_element < self.r.tension_atterrissage
                    and self.etat not in (ATTERRISSAGE,)):
                self._passer(ATTERRISSAGE, o.t, cmds,
                             f"batterie à {o.tension_element:.2f} V par élément")
            elif (o.t - self.t_armement > self.r.duree_mission_max
                  and self.etat not in (ATTERRISSAGE,)):
                self._passer(ATTERRISSAGE, o.t, cmds, "durée maximale de mission")

        getattr(self, "_etat_" + self.etat.lower())(o, cmds)
        return cmds

    def forcer_atterrissage(self, t):
        """Demande de l'opérateur (/mission/atterrir). Sans effet hors vol."""
        cmds = []
        if self.etat in EN_VOL and self.etat != ATTERRISSAGE:
            self._passer(ATTERRISSAGE, t, cmds, "demande de l'opérateur")
        return cmds

    def _pose(self, o):
        h = self.hauteur(o)
        return h is None or h < 0.3

    # ------------------------------------------------------------ états

    def _etat_attente(self, o, cmds):
        if o.connecte and o.demarrage:
            if o.arme:
                self._passer(ECHEC, o.t, cmds, "drone déjà armé au démarrage de la mission")
                return
            self._passer(ORIGINE, o.t, cmds)

    def _etat_origine(self, o, cmds):
        # Sans origine, ArduPilot n'émet pas de position locale. Une position reçue après
        # l'envoi de l'origine vaut donc confirmation, même si GPS_GLOBAL_ORIGIN n'est pas
        # renvoyé par la Pixhawk.
        if o.position is not None and (o.origine_recue or self.t_demande >= self.t_etat):
            self._passer(GUIDED, o.t, cmds)
            return
        if o.t - self.t_etat > self.r.delai_origine:
            self._passer(ECHEC, o.t, cmds, "origine EKF non confirmée")
            return
        if self._relancer(o.t):
            cmds.append(DefinirOrigine())

    def _etat_guided(self, o, cmds):
        if o.mode == "GUIDED":
            self._passer(ARMEMENT, o.t, cmds)
            return
        if o.t - self.t_etat > self.r.delai_mode:
            self._passer(ECHEC, o.t, cmds, "mode GUIDED refusé")
            return
        if self._relancer(o.t):
            cmds.append(ChangerMode("GUIDED"))

    def _etat_armement(self, o, cmds):
        if o.mode != "GUIDED":
            self._passer(REPRISE_MANUELLE, o.t, cmds, f"mode {o.mode} avant l'armement")
            return
        if o.arme:
            self.t_armement = o.t
            self.sol = o.position.z if o.position is not None else None
            self._passer(DECOLLAGE, o.t, cmds)
            # Décoller tout de suite : ArduPilot désarme après 10 s sans décollage.
            cmds.append(Decoller(self.r.hauteur_vol))
            self.t_demande = o.t
            return
        if o.t - self.t_etat > self.r.delai_armement:
            self._passer(ECHEC, o.t, cmds, "armement refusé (voir les messages de pré-armement)")
            return
        if self._relancer(o.t):
            cmds.append(Armer())

    def _etat_decollage(self, o, cmds):
        h = self.hauteur(o)
        if h is not None and h >= 0.9 * self.r.hauteur_vol:
            self._entrer_recherche(o, cmds)
            return
        if o.t - self.t_etat > self.r.delai_decollage:
            self._passer(ATTERRISSAGE, o.t, cmds, "hauteur de vol non atteinte")

    def _entrer_recherche(self, o, cmds):
        self._passer(RECHERCHE, o.t, cmds)
        if o.position is not None and self.sol is not None:
            lacet = lacet_quaternion(o.attitude) if o.attitude else 0.0
            self.tenue = ConsignePosition(o.position.x, o.position.y,
                                          self.sol + self.r.hauteur_vol, lacet)
        else:
            self.tenue = None

    def _etat_recherche(self, o, cmds):
        if self.tenue is not None:
            cmds.append(self.tenue)
        else:
            cmds.append(ConsigneVitesse(0.0, 0.0, self._tenir_hauteur(o)))
        if (self.t_vue_depuis is not None
                and o.t - self.t_vue_depuis >= self.r.duree_confirmation):
            self._passer(CENTRAGE, o.t, cmds, "cible confirmée")
            return
        if o.t - self.t_etat > self.r.duree_recherche_max:
            self._passer(ATTERRISSAGE, o.t, cmds, "cible non trouvée, atterrissage sur place")

    def _etat_centrage(self, o, cmds):
        if self.r.methode == "A":
            # ArduPilot centre et pose à partir des LANDING_TARGET. On demande LAND,
            # puis on surveille jusqu'au désarmement.
            if o.mode != "LAND" and self._relancer(o.t):
                cmds.append(ChangerMode("LAND"))
            return
        self._centrer_b(o, cmds, descendre=False)

    def _etat_descente(self, o, cmds):
        h = self.hauteur(o)
        if h is not None and h <= self.r.hauteur_finale:
            self._passer(ATTERRISSAGE, o.t, cmds, f"sous {self.r.hauteur_finale:.2f} m")
            return
        self._centrer_b(o, cmds, descendre=True)

    def _centrer_b(self, o, cmds, descendre):
        ecart = self.ecart(o) if self.cible_fraiche(o) else None
        if ecart is None:
            # Cible perdue : on s'arrête sur place, à la même hauteur.
            cmds.append(ConsigneVitesse(0.0, 0.0, 0.0 if descendre else self._tenir_hauteur(o)))
            self.t_stable_depuis = None
            dernier = o.mesure.t_capture if o.mesure is not None else self.t_etat
            if o.t - max(dernier, self.t_etat) > self.r.retour_recherche:
                cmds.append(Journal("cible perdue, retour en recherche"))
                self._entrer_recherche(o, cmds)
            return
        ex, ey = ecart
        distance = math.hypot(ex, ey)
        if distance < self.r.zone_morte:
            vx, vy = 0.0, 0.0
        else:
            vx, vy = saturer(self.r.gain_xy * ex, self.r.gain_xy * ey, self.r.vitesse_xy_max)
        if descendre:
            # On ne descend que centré, sinon on corrige d'abord.
            vz = -self.r.vitesse_descente if distance < 2 * self.r.ecart_max else 0.0
        else:
            vz = self._tenir_hauteur(o)
        cmds.append(ConsigneVitesse(vx, vy, vz))

        if descendre:
            return
        v = o.vitesse.norme_horizontale() if o.vitesse is not None else float("inf")
        if distance < self.r.ecart_max and v < self.r.vitesse_max:
            if self.t_stable_depuis is None:
                self.t_stable_depuis = o.t
            if o.t - self.t_stable_depuis >= self.r.duree_stable:
                self._passer(DESCENTE, o.t, cmds,
                             f"centré à {distance * 100:.0f} cm, {v:.2f} m/s")
        else:
            self.t_stable_depuis = None

    def _etat_atterrissage(self, o, cmds):
        if o.mode != "LAND" and self._relancer(o.t):
            cmds.append(ChangerMode("LAND"))
