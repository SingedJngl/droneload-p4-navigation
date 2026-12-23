"""Machine à états des missions de démonstration, sans ROS.

La machine reçoit une `Observation` à chaque pas et rend une liste de commandes. Elle n'appelle
rien elle-même : le nœud ROS (`mission_node.py`) traduit les commandes en appels MAVROS. Ce
découpage permet de la tester hors ROS et contre le SITL (`sitl/banc_sitl.py`).

Une mission est un plan : une suite d'étapes, chacune visant un ArUco.

- Mission 1 : `[Poser(0)]`. Décollage à 1,5 m, recherche de l'ArUco 0 devant le nez, approche,
  puis precision landing.
- Mission 2 : `[Larguer(1, chercher=False), Poser(0, chercher=False)]`. Le drone décolle posé sur
  l'ArUco 0, avec l'ArUco 1 collé à côté : approche et largage sur l'ArUco 1 à 1,0 m, remontée
  à 1,5 m, puis approche sur l'ArUco 0 et precision landing. Aucune recherche : si un ArUco n'est
  pas vu ou est perdu, LAND sur place.
- Mission 3 : `[PoserSurPlace()]`. Décollage à la hauteur de vol, stationnaire au-dessus du point
  de décollage pendant `duree_stationnaire`, puis LAND. Ni vision ni ArUco.
- Mission 4 : `[Poser(0, chercher=False)]`. Le drone décolle posé sur l'ArUco 0. Centrage sur
  l'ArUco 0 à la hauteur de vol pendant `duree_stationnaire`, puis posé dessus. Pas de recherche :
  ArUco non vu ou perdu = LAND sur place.

Les missions 3 et 4 découpent la mission 1 en essais plus simples (demande de Tom, 11/12).

Séquence :

    ATTENTE → ORIGINE → GUIDED → (SAISIE si largage) → ARMEMENT → DECOLLAGE
    puis pour chaque étape : RECHERCHE → APPROCHE →   (sans recherche : APPROCHE directement)
        Larguer : DESCENTE_LARGAGE → LARGAGE → REMONTEE
        Poser A : PRECISION_LANDING → TERMINEE
        Poser B : DESCENTE → ATTERRISSAGE → TERMINEE
        Poser sur place (mission 3) : STATIONNAIRE → ATTERRISSAGE → TERMINEE

RECHERCHE va d'abord vers la position mémorisée de l'ArUco s'il a déjà été vu (en mission 2,
l'ArUco 0 est souvent vu pendant l'approche de l'ArUco 1). Sinon, elle balaie la ligne du cap de
décollage : aller jusqu'à `distance_recherche_max`, puis retour au point de décollage.

PRECISION_LANDING ouvre le relais de l'ArUco en LANDING_TARGET, tient le centrage en GUIDED
pendant `duree_acquisition`, puis passe en LAND. Le relais est coupé dès la sortie de cet état.
Raison : avec PLND_ENABLED, ArduPilot suit la dernière cible reçue dans tout LAND, y compris
celui du pilote ou d'un repli.

Garde contre un drone qui s'éloigne de la cible (`glissement_max`, inactive à 0). Elle se
déclenche si l'ArUco, posé au sol, semble se déplacer, ou si la position ou la vitesse EKF ne
suit pas la consigne. Le drone descend alors à plat jusqu'au sol, sans position horizontale.
Raison : LAND garde l'inclinaison en cours, et un EKF qui ne voit pas la dérive ne la freine pas.

ATTERRISSAGE sert aussi de repli (ArUco non trouvé, batterie, durée) : LAND sur place.
États finaux d'erreur : REPRISE_MANUELLE (le pilote a changé de mode), PERTE_LIAISON, ECHEC.
Dans ces états, la machine n'envoie plus aucune commande.

Demande d'atterrissage de l'opérateur (`forcer_atterrissage`, service /mission/atterrir) :
- en vol : LAND sur place ;
- avant l'armement (ATTENTE à SAISIE) : ANNULEE, état final, rien n'a été armé ;
- en ARMEMENT : ANNULATION. Un Armer déjà parti peut encore prendre effet, et l'armement n'est
  vu qu'au HEARTBEAT suivant (1 Hz). ANNULATION désarme si le drone est vu armé, et ne passe en
  ANNULEE qu'après l'avoir vu désarmé pendant `attente_annulation`.

Réinitialisation (`reinitialiser`, service /mission/reinitialiser) : remet la machine en ATTENTE
depuis un état final, seulement si la liaison MAVROS est active et le drone désarmé.
"""

import math
from collections import deque
from dataclasses import dataclass, field
from statistics import median
from typing import Dict, List, Optional, Tuple

from .geometrie import Vecteur, ecart_horizontal_enu, lacet_quaternion, saturer

# ------------------------------------------------------------------ états

ATTENTE = "ATTENTE"
ORIGINE = "ORIGINE"
GUIDED = "GUIDED"
SAISIE = "SAISIE"
ARMEMENT = "ARMEMENT"
DECOLLAGE = "DECOLLAGE"
RECHERCHE = "RECHERCHE"
APPROCHE = "APPROCHE"
DESCENTE_LARGAGE = "DESCENTE_LARGAGE"
LARGAGE = "LARGAGE"
REMONTEE = "REMONTEE"
STATIONNAIRE = "STATIONNAIRE"
PRECISION_LANDING = "PRECISION_LANDING"
DESCENTE = "DESCENTE"
ATTERRISSAGE = "ATTERRISSAGE"
ANNULATION = "ANNULATION"
TERMINEE = "TERMINEE"
ANNULEE = "ANNULEE"
REPRISE_MANUELLE = "REPRISE_MANUELLE"
PERTE_LIAISON = "PERTE_LIAISON"
ECHEC = "ECHEC"

FINAUX = {TERMINEE, ANNULEE, REPRISE_MANUELLE, PERTE_LIAISON, ECHEC}
EN_VOL = {DECOLLAGE, RECHERCHE, APPROCHE, DESCENTE_LARGAGE, LARGAGE, REMONTEE, STATIONNAIRE,
          PRECISION_LANDING, DESCENTE, ATTERRISSAGE}
EN_GUIDED = {DECOLLAGE, RECHERCHE, APPROCHE, DESCENTE_LARGAGE, LARGAGE, REMONTEE, STATIONNAIRE,
             DESCENTE}
EN_SUIVI = {APPROCHE, DESCENTE_LARGAGE, DESCENTE}      # la mission se guide sur l'ArUco de l'étape

# Garde, glissement de l'ArUco : distance entre la médiane des premières positions calculées et
# celle des dernières. La médiane écarte une ou deux images aberrantes.
NB_PREMIERES, NB_DERNIERES = 8, 5
# Garde, suivi de la consigne : sur les FENETRE_SUIVI dernières secondes, déplacement vu par l'EKF
# rapporté au déplacement attendu, jugé à partir de SUIVI_MIN mètres attendus. L'attendu est la
# consigne retardée de RETARD_SUIVI (premier ordre), la réponse du drone. Traces SITL du 22/12 :
# le rapport reste au-dessus de 89 % sur 16 vols sains, 63 % en ajoutant 0,3 s de retard. Il
# passe sous 60 % 1,6 à 2,9 s après une mise à zéro du flux, mais pas toujours en plein mouvement.
FENETRE_SUIVI = 4.0        # s
RETARD_SUIVI = 0.9         # s
SUIVI_MIN = 0.3            # m
PART_SUIVIE_MIN = 0.6
# Garde, survitesse : vitesse EKF maximale, en multiple de la plus grande vitesse commandée. Un
# flux qui s'annule en plein mouvement emballe la vitesse EKF au lieu de la figer (seuil franchi
# en 3 à 5 s). En vol sain, elle reste sous 1,4 fois la consigne (mêmes traces).
SURVITESSE = 2.0
# Descente à plat de la garde : au-delà, si le drone n'est pas au sol, la Pixhawk ignore la
# consigne d'assiette. On demande alors LAND. De 1,5 m à 0,5 m/s, la descente prend 3 s.
DUREE_A_PLAT_MAX = 10.0    # s


# ----------------------------------------------------------------- étapes

@dataclass(frozen=True)
class Poser:
    """Se poser sur l'ArUco `ident`. A : precision landing d'ArduPilot. B : descente en GUIDED.

    `chercher` faux : l'ArUco doit être sous le drone (missions 2 et 4). Pas de recherche ; s'il
    n'est pas vu ou s'il est perdu, LAND sur place.
    `tenir_centrage` vrai : tient le centrage pendant `duree_stationnaire` avant de poser (mission 4)."""
    ident: int
    methode: str = "A"
    chercher: bool = True
    tenir_centrage: bool = False


@dataclass(frozen=True)
class PoserSurPlace:
    """Stationnaire au-dessus du point de décollage, puis LAND. Aucune vision (mission 3)."""
    ident = None


@dataclass(frozen=True)
class Larguer:
    """Larguer la charge sur l'ArUco `ident`, puis remonter à la hauteur de vol.

    `chercher` faux : l'ArUco doit être sous le drone (mission 2). Pas de recherche ; s'il n'est
    pas vu ou s'il est perdu, LAND sur place sans larguer."""
    ident: int
    chercher: bool = True


def plan_mission(numero: int, methode_pose: str = "A") -> list:
    if numero == 1:
        return [Poser(0, methode_pose)]
    if numero == 2:
        return [Larguer(1, chercher=False), Poser(0, methode_pose, chercher=False)]
    if numero == 3:
        return [PoserSurPlace()]
    if numero == 4:
        return [Poser(0, methode_pose, chercher=False, tenir_centrage=True)]
    raise ValueError("mission doit valoir 1, 2, 3 ou 4")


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
class Desarmer:
    """MAV_CMD_COMPONENT_ARM_DISARM, param1 = 0, sans forçage. Sert à l'annulation au sol et à la
    fin d'une descente à plat. ArduPilot 4.7.2 refuse ce désarmement si le drone n'est pas posé
    (land_complete) et l'accepte s'il est déjà désarmé (AP_Arming_Copter.cpp, GCS_Common.cpp)."""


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
class DescenteAPlat:
    """Assiette nulle, cap tenu (rad, ENU), descente à WP_SPD_DN. Mode GUIDED, comme
    /mavros/setpoint_raw/attitude avec une poussée nulle (« poussée » = vitesse verticale tant
    que GUID_OPTIONS vaut 0). Aucune position horizontale n'intervient."""
    lacet: float


@dataclass(frozen=True)
class Pince:
    """MAV_CMD_DO_GRIPPER. `lacher` vrai : libère la charge (param2 = 0), sinon serre (1)."""
    lacher: bool


@dataclass(frozen=True)
class SuivreCible:
    """Indique au nœud quel ArUco relayer en LANDING_TARGET (precision landing), ou aucun.

    Envoyée à l'entrée et à la sortie de PRECISION_LANDING, par `Machine._passer`."""
    ident: Optional[int]


@dataclass(frozen=True)
class Journal:
    texte: str


# ------------------------------------------------------- entrées, réglages

@dataclass(frozen=True)
class Mesure:
    """Une sortie de /vision/cible_<id>, avec l'attitude et la position du drone à la capture."""
    ecart_flu: Vecteur
    t_capture: float
    attitude: Optional[Tuple[float, float, float, float]] = None
    position: Optional[Vecteur] = None


@dataclass
class Observation:
    t: float                                  # temps du nœud, en secondes
    connecte: bool = False                    # /mavros/state reçu récemment et connected
    t_etat_mavros: Optional[float] = None     # réception du dernier /mavros/state (temps du nœud)
    arme: bool = False
    mode: str = ""
    position: Optional[Vecteur] = None        # ENU local
    vitesse: Optional[Vecteur] = None         # ENU local
    attitude: Optional[Tuple[float, float, float, float]] = None
    hauteur_telemetre: Optional[float] = None
    tension_element: Optional[float] = None   # V par élément, None si inconnue
    origine_recue: bool = False               # GPS_GLOBAL_ORIGIN renvoyé par la Pixhawk
    demarrage: bool = False                   # ordre de l'opérateur
    defaut_vision: str = ""                   # /vision ne tourne pas : raison. Vide si tout va bien
    mesures: Dict[int, Mesure] = field(default_factory=dict)   # dernière mesure par ArUco


@dataclass
class Reglages:
    hauteur_vol: float = 1.5           # m, décollage, recherche et approche
    hauteur_largage: float = 1.0       # m
    # recherche
    vitesse_recherche: float = 0.3     # m/s le long du cap de décollage
    distance_recherche_max: float = 2.5  # m devant le point de décollage
    gain_ligne: float = 0.8            # (m/s) par m d'écart à la ligne de balayage
    duree_confirmation: float = 0.5    # s de cible vue sans trou avant l'approche
    duree_recherche_max: float = 40.0  # s par étape, au-delà : atterrissage sur place
    delai_memoire: float = 8.0         # s max vers une position mémorisée sans revoir l'ArUco
    # approche, centrage
    gain_xy: float = 0.8               # (m/s) par m d'écart
    vitesse_xy_max: float = 0.3        # m/s
    gain_z: float = 1.0                # (m/s) par m d'écart de hauteur
    vitesse_z_max: float = 0.3         # m/s
    zone_morte: float = 0.03           # m
    seuil_approche: float = 0.20       # m, écart sous lequel l'approche est finie
    duree_approche: float = 0.5        # s
    perte_cible: float = 0.5           # s sans message = cible perdue (contrat /vision/cible)
    retour_recherche: float = 3.0      # s de cible perdue avant de revenir en RECHERCHE
    # largage
    ecart_max: float = 0.10            # m
    vitesse_max: float = 0.15          # m/s
    tolerance_hauteur: float = 0.15    # m
    duree_stable: float = 1.0          # s
    duree_apres_largage: float = 1.5   # s de stationnaire après l'ordre de largage
    vitesse_descente: float = 0.25     # m/s
    # posé, méthode A
    # s de centrage, ArUco relayé, avant LAND. ArduPilot met 2 s à initialiser son filtre après
    # la première cible (EKF_INIT_TIME_MS, AC_PrecLand.cpp, 4.7.2) : il descendrait sans corriger
    # avec PLND_STRICT 0, ou s'arrêterait en l'air avec PLND_STRICT 1.
    duree_acquisition: float = 2.5
    # posé, méthode B
    hauteur_finale: float = 0.40       # m, sous laquelle on passe en LAND
    position_camera: Vecteur = field(default_factory=lambda: Vecteur(0.0, 0.0, 0.0))
    # sécurité
    tension_atterrissage: float = 3.5  # V par élément, 0 pour désactiver
    duree_mission_max: float = 240.0   # s après l'armement
    # m, déplacement apparent maximal de l'ArUco pendant l'approche. Il est posé au sol : au-delà,
    # la rotation de la caméra, le cap ou la position EKF est faux, et la consigne peut éloigner
    # le drone (log 74). Active aussi le contrôle du suivi de la consigne par l'EKF. 0 = garde
    # inactive, en attendant un seuil tiré des valeurs journalisées en vol.
    glissement_max: float = 0.0
    # s depuis le dernier /mavros/state reçu. MAVROS ne le publie qu'au HEARTBEAT (1 Hz) : 2,5 s
    # tolèrent un HEARTBEAT manqué, pas deux, et restent sous GUID_TIMEOUT (3 s).
    perte_liaison: float = 2.5
    # répétition des demandes à la Pixhawk
    periode_demande: float = 2.0       # s
    delai_origine: float = 30.0        # s
    delai_mode: float = 15.0           # s
    delai_armement: float = 30.0       # s
    delai_decollage: float = 20.0      # s
    duree_saisie: float = 1.0          # s laissées au servo pour serrer avant l'armement
    # s vu désarmé avant ANNULEE : un Armer en file dans MAVROS peut attendre son accusé 5 s,
    # puis l'armement n'est vu qu'au HEARTBEAT suivant (1 s).
    attente_annulation: float = 6.0
    # missions 3 et 4
    duree_stationnaire: float = 5.0    # s de stationnaire (3) ou de centrage tenu (4) avant le posé
    delai_centrage: float = 30.0       # s pour tenir ce centrage (4), sinon LAND sur place


# ---------------------------------------------------------------- machine

class Machine:
    def __init__(self, reglages: Reglages, plan: list):
        self.r = reglages
        if not plan or not isinstance(plan[-1], (Poser, PoserSurPlace)):
            raise ValueError("le plan doit finir par Poser ou PoserSurPlace")
        for e in plan:
            if isinstance(e, Poser) and e.methode not in ("A", "B"):
                raise ValueError("methode doit valoir A ou B")
        self.plan = list(plan)
        self._initialiser_etat(0.0)

    def _initialiser_etat(self, t=0.0):
        self.i_etape = 0
        self.etat = ATTENTE
        self.t_etat = t
        self.t_demande = -1e9
        self.t_armement = None
        self.sol = None                 # z local au sol, relevé à l'armement
        self.depart = None              # (x, y) ENU du point de décollage
        self.cap = None                 # (cos, sin) du cap de décollage en ENU
        self.sens_balayage = 1
        self.t_vue_depuis: Dict[int, float] = {}
        self.memoire: Dict[int, Tuple[float, float]] = {}
        self.t_derniere_mesure_memo: Dict[int, float] = {}
        self.t_ralliement_memoire: Optional[float] = None
        self.t_stable_depuis = None
        self.t_derniere_liaison = None
        self.t_desarme_depuis = None    # ANNULATION : drone vu désarmé sans interruption depuis
        self.raison = ""
        self.reussie = False
        self.largages = 0
        self.cause_repli = ""
        self._oublier_glissement()
        self.deplacements = deque()     # (t, x et y attendus, position EKF)
        self.vitesse_attendue = (0.0, 0.0)
        self.part_suivie, self.part_suivie_min = None, math.inf
        self.vitesse_ekf = self.vitesse_ekf_max = 0.0
        self.divergence_journalisee = False
        self.lacet_a_plat = None        # cap de la descente à plat décidée par la garde

    # ---------------------------------------------------------- outils

    @property
    def etape(self):
        return self.plan[self.i_etape] if self.i_etape < len(self.plan) else None

    def _passer(self, etat, t, cmds, raison=""):
        cmds.append(Journal(f"{self.etat} → {etat}" + (f" : {raison}" if raison else "")))
        # Seul endroit qui ouvre et coupe le relais LANDING_TARGET : aucune sortie de
        # PRECISION_LANDING, état final compris, ne peut le laisser ouvert.
        if etat == PRECISION_LANDING:
            cmds.append(SuivreCible(self.etape.ident))
        elif self.etat == PRECISION_LANDING:
            cmds.append(SuivreCible(None))
        if self.etat in EN_SUIVI and etat not in EN_SUIVI and self.glissement is not None:
            suivi = ("" if self.part_suivie_min == math.inf
                     else f"position EKF suivie à {100 * self.part_suivie_min:.0f} % au moins, ")
            cmds.append(Journal(
                f"ArUco {self.etape.ident} : glissement maximal {self.glissement:.2f} m, {suivi}"
                f"vitesse EKF {self.vitesse_ekf_max:.2f} m/s au plus, "
                + (f"seuil {self.r.glissement_max:.2f} m" if self.r.glissement_max > 0
                   else "garde inactive")))
        if etat == APPROCHE:
            self._oublier_glissement()
        self.etat, self.t_etat, self.t_demande = etat, t, -1e9
        self.t_stable_depuis = None
        self.t_ralliement_memoire = None
        self.t_desarme_depuis = None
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

    def fraiche(self, o: Observation, ident):
        me = o.mesures.get(ident)
        return me is not None and o.t - me.t_capture <= self.r.perte_cible

    def _ecart_capture(self, o: Observation, ident):
        """Écart horizontal ENU ArUco − drone à l'instant de la capture, corrigé de l'attitude."""
        if not self.fraiche(o, ident):
            return None
        me = o.mesures[ident]
        attitude = me.attitude or o.attitude
        if attitude is None:
            return None
        try:
            return ecart_horizontal_enu(me.ecart_flu, attitude, self.r.position_camera)
        except ValueError:
            return None

    def ecart(self, o: Observation, ident):
        """Écart horizontal ENU ArUco − drone maintenant.

        La mesure peut avoir jusqu'à `perte_cible` (0,5 s) : on retire le déplacement du drone
        depuis la capture, si les deux positions EKF sont connues. Elles sont fraîches toutes
        les deux : le nœud date `Mesure.position` à la capture et périme `o.position`."""
        e = self._ecart_capture(o, ident)
        if e is None:
            return None
        me = o.mesures[ident]
        if me.position is not None and o.position is not None:
            return (e[0] - (o.position.x - me.position.x), e[1] - (o.position.y - me.position.y))
        return e

    def _vz_vers(self, o, hauteur_voulue, vmax=None):
        h = self.hauteur(o)
        if h is None:
            return 0.0
        vmax = self.r.vitesse_z_max if vmax is None else vmax
        return max(-vmax, min(vmax, self.r.gain_z * (hauteur_voulue - h)))

    def _modes_attendus(self):
        if self.etat in EN_GUIDED:
            return {"GUIDED"}
        if self.etat in (PRECISION_LANDING, ATTERRISSAGE):
            return {"GUIDED", "LAND"}
        return None

    def _confirme(self, o: Observation, ident) -> bool:
        """Vrai si `ident` est frais et vu sur au moins `duree_confirmation` entre captures.

        Comparer `me.t_capture - debut` (et non `o.t - debut`) exige plusieurs images espacées
        d'au moins `duree_confirmation` : une détection isolée qui vieillit dans `o.mesures`
        jusqu'à `perte_cible` ne suffit jamais à confirmer la cible."""
        if not self.fraiche(o, ident):
            return False
        debut = self.t_vue_depuis.get(ident)
        return (debut is not None
                and o.mesures[ident].t_capture - debut >= self.r.duree_confirmation - 1e-9)

    def _memoriser(self, o):
        """Position ENU de chaque ArUco confirmé, pour y revenir s'il sort du champ.

        Ne mémorise qu'une fois par nouvelle capture et exige soit le suivi actif de l'ArUco de
        l'étape, soit une cible confirmée : une détection isolée ne doit pas détourner la
        recherche, ni une position EKF figée faire reculer le point mémorisé pendant la fenêtre
        `perte_cible`. L'exemption de suivi ne vaut que pour l'ArUco de l'étape : en mission 2,
        une détection isolée de l'ArUco 0 pendant l'approche de l'ArUco 1 n'est pas retenue."""
        ident_etape = self.etape.ident if self.etape is not None else None
        for ident, me in o.mesures.items():
            if not self.fraiche(o, ident):
                continue
            if me.t_capture == self.t_derniere_mesure_memo.get(ident):
                continue
            suivi = ident == ident_etape and self.etat in EN_SUIVI
            if not (suivi or self._confirme(o, ident)):
                continue
            # Écart à la capture, pas compensé : il s'ajoute à la position du drone à la capture.
            e = self._ecart_capture(o, ident)
            if e is None:
                continue
            if me.position is not None:
                px, py = me.position.x, me.position.y
            elif o.position is not None:
                retard = min(max(0.0, o.t - me.t_capture), 0.25)
                vx, vy = (o.vitesse.x, o.vitesse.y) if o.vitesse is not None else (0.0, 0.0)
                px, py = o.position.x - vx * retard, o.position.y - vy * retard
            else:
                continue
            self.memoire[ident] = (px + e[0], py + e[1])
            self.t_derniere_mesure_memo[ident] = me.t_capture
            if suivi:
                self._mesurer_glissement(*self.memoire[ident])

    # ----------------------------------------------------------- garde

    def _oublier_glissement(self):
        self.premieres = []                          # positions ENU de l'ArUco de l'étape
        self.dernieres = deque(maxlen=NB_DERNIERES)
        self.glissement = None                       # m, maximum depuis l'entrée en APPROCHE

    def _mesurer_glissement(self, x, y):
        if len(self.premieres) < NB_PREMIERES:
            self.premieres.append((x, y))
            return
        self.dernieres.append((x, y))
        if len(self.dernieres) == NB_DERNIERES:
            x0, y0 = (median(c) for c in zip(*self.premieres))
            x1, y1 = (median(c) for c in zip(*self.dernieres))
            self.glissement = max(self.glissement or 0.0, math.hypot(x1 - x0, y1 - y0))

    def _suivre_consigne(self, o, cmds):
        """Relève la vitesse EKF, et la part du déplacement attendu que l'EKF a vue sur
        FENETRE_SUIVI s (None s'il est trop court). Seulement sous consigne de vitesse."""
        self.part_suivie, self.vitesse_ekf = None, 0.0
        consigne = next((c for c in cmds if isinstance(c, ConsigneVitesse)), None)
        if consigne is None or o.position is None:
            self.deplacements.clear()
            self.vitesse_attendue = (0.0, 0.0)
            return
        if o.vitesse is not None:
            self.vitesse_ekf = o.vitesse.norme_horizontale()
            self.vitesse_ekf_max = max(self.vitesse_ekf_max, self.vitesse_ekf)
        t, x, y, _ = self.deplacements[-1] if self.deplacements else (o.t, 0.0, 0.0, None)
        dt = max(0.0, min(o.t - t, 0.5))             # borné : un saut d'horloge ne compte pas
        a = min(1.0, dt / RETARD_SUIVI)
        vx, vy = self.vitesse_attendue
        vx, vy = vx + (consigne.vx - vx) * a, vy + (consigne.vy - vy) * a
        self.vitesse_attendue = (vx, vy)
        self.deplacements.append((o.t, x + vx * dt, y + vy * dt, o.position))
        while self.deplacements[0][0] < o.t - FENETRE_SUIVI:
            self.deplacements.popleft()
        _, x0, y0, p0 = self.deplacements[0]
        attendu = max(math.hypot(x - x0, y - y0) for _, x, y, _ in self.deplacements)
        if attendu >= SUIVI_MIN:
            vu = max(math.hypot(p.x - p0.x, p.y - p0.y) for _, _, _, p in self.deplacements)
            self.part_suivie = vu / attendu
            self.part_suivie_min = min(self.part_suivie, self.part_suivie_min)

    def _divergence(self):
        """Raison de ne plus croire l'EKF ou la caméra. Vide en vol sain."""
        if self.part_suivie is not None and self.part_suivie < PART_SUIVIE_MIN:
            return ("la position EKF ne suit que "
                    f"{100 * self.part_suivie:.0f} % du déplacement demandé")
        consigne_max = max(self.r.vitesse_recherche, self.r.vitesse_xy_max)
        if self.vitesse_ekf > SURVITESSE * consigne_max:
            return (f"vitesse EKF de {self.vitesse_ekf:.2f} m/s pour une consigne de "
                    f"{consigne_max:.2f} m/s au plus")
        if (self.r.glissement_max > 0 and self.etat in EN_SUIVI
                and (self.glissement or 0.0) > self.r.glissement_max):
            return (f"l'ArUco {self.etape.ident} semble se déplacer de {self.glissement:.2f} m : "
                    "rotation de la caméra, cap ou position EKF faux")
        return ""

    def _garder(self, o, cmds):
        """Descente à plat si le drone s'éloigne sans le savoir.

        La même réaction pour toutes les causes : au déclenchement, on ne sait pas si l'EKF voit
        encore le mouvement, et LAND s'y fie."""
        cause = self._divergence()
        if not cause:
            return
        if self.r.glissement_max > 0:
            if o.attitude is not None:               # sans cap connu : LAND
                self.lacet_a_plat = lacet_quaternion(o.attitude)
            self._repli(o.t, cmds, cause)
        elif not self.divergence_journalisee:
            self.divergence_journalisee = True
            cmds.append(Journal(cause + ", garde inactive"))

    def forcer_atterrissage(self, t):
        """Demande de l'opérateur (/mission/atterrir). Rend (acceptée, texte, commandes).

        - En vol : LAND sur place.
        - Avant l'armement (ATTENTE à SAISIE) : ANNULEE. Aucun Armer n'est encore parti.
        - En ARMEMENT : ANNULATION. Un Armer déjà parti peut encore prendre effet.
        - Refusée si la mission est finie, ou si un posé ou une annulation est déjà en cours.
        """
        cmds = []
        if self.etat in FINAUX:
            return False, f"mission finie ({self.etat}), rien à faire", cmds
        if self.etat in (ATTERRISSAGE, PRECISION_LANDING):
            return False, f"posé déjà en cours ({self.etat})", cmds
        if self.etat == ANNULATION:
            return False, "annulation déjà en cours", cmds
        if self.etat in EN_VOL:
            self._repli(t, cmds, "demande de l'opérateur")
            return True, "atterrissage sur place demandé", cmds
        if self.etat == ARMEMENT:
            self._passer(ANNULATION, t, cmds,
                         "demande de l'opérateur, désarmement si l'armement a pris")
            return True, "mission annulée, désarmement si l'armement a pris", cmds
        self._passer(ANNULEE, t, cmds, "annulée par l'opérateur avant l'armement")
        return True, "mission annulée avant l'armement", cmds

    def reinitialiser(self, o: Observation):
        """Remet la machine en ATTENTE (/mission/reinitialiser). Rend (acceptée, texte, commandes).

        Exige un état final (`FINAUX`), une liaison MAVROS fraîche (`o.connecte`) et un drone
        désarmé (`not o.arme`). Raison : en `REPRISE_MANUELLE` ou `PERTE_LIAISON`, le drone peut
        encore voler sous contrôle du pilote ; sans liaison, l'état d'armement est inconnu."""
        cmds = []
        if self.etat == ATTENTE:
            return False, "mission déjà en ATTENTE", cmds
        if self.etat not in FINAUX:
            return False, f"mission en cours ({self.etat}), réinitialisation refusée", cmds
        if not o.connecte:
            return False, "MAVROS non connecté à la Pixhawk, réinitialisation refusée", cmds
        if o.arme:
            return False, "drone encore armé, désarmer avant de réinitialiser", cmds
        ancien = self.etat
        self._initialiser_etat(o.t)
        self.t_derniere_liaison = o.t_etat_mavros if o.t_etat_mavros is not None else o.t
        cmds.append(SuivreCible(None))
        cmds.append(Journal(f"{ancien} → {ATTENTE} : mission réinitialisée"))
        return True, "mission réinitialisée, en attente de /mission/demarrer", cmds

    def _relever_depart(self, o, au_sol):
        """Point de décollage, cap et sol, relevés à l'armement (`au_sol`), sinon dès que la
        pose revient. Raison : une pose périmée à l'armement laisserait RECHERCHE sans ligne de
        balayage, ou avec un cap faux.

        Le sol est aligné sur le télémètre : la hauteur de secours (z − sol) vaut alors sa
        lecture, garde au sol comprise. Hors du sol, on ne le relève qu'avec le télémètre :
        sans lui, z ne dirait pas à quelle hauteur est le drone."""
        if o.position is not None:
            if self.depart is None:
                self.depart = (o.position.x, o.position.y)
            if self.sol is None and (au_sol or o.hauteur_telemetre is not None):
                self.sol = o.position.z - (o.hauteur_telemetre or 0.0)
        if self.cap is None and o.attitude is not None:
            lacet = lacet_quaternion(o.attitude)
            self.cap = (math.cos(lacet), math.sin(lacet))

    def _repli(self, t, cmds, cause):
        self.cause_repli = cause
        self._passer(ATTERRISSAGE, t, cmds, cause)

    def _pose(self, o):
        h = self.hauteur(o)
        return h is None or h < 0.3

    # ------------------------------------------------------------- pas

    def pas(self, o: Observation) -> List[object]:
        cmds: List[object] = []
        if self.etat in FINAUX:
            return cmds

        if o.connecte:
            # Âge réel de la liaison : réception du dernier /mavros/state, donnée par le nœud.
            # Sans elle (simulateur, banc SITL), l'instant de ce pas.
            self.t_derniere_liaison = o.t_etat_mavros if o.t_etat_mavros is not None else o.t

        for ident in set(o.mesures) | set(self.t_vue_depuis):
            if self.fraiche(o, ident):
                self.t_vue_depuis.setdefault(ident, o.mesures[ident].t_capture)
            else:
                self.t_vue_depuis.pop(ident, None)
        self._memoriser(o)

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
                if self.etat in (ATTERRISSAGE, PRECISION_LANDING, DESCENTE) and self._pose(o):
                    self.reussie = self.etat != ATTERRISSAGE or not self.cause_repli
                    raison = ("posé et désarmé" if self.reussie
                              else f"posé sur place ({self.cause_repli})")
                    self._passer(TERMINEE, o.t, cmds, raison)
                else:
                    self._passer(ECHEC, o.t, cmds, "désarmé en vol")
                return cmds
            attendus = self._modes_attendus()
            if attendus is not None and o.mode not in attendus:
                self._passer(REPRISE_MANUELLE, o.t, cmds, f"mode {o.mode} imposé de l'extérieur")
                return cmds
            if self.etat not in (ATTERRISSAGE, PRECISION_LANDING):
                if (o.tension_element is not None and self.r.tension_atterrissage > 0
                        and o.tension_element < self.r.tension_atterrissage):
                    self._repli(o.t, cmds, f"batterie à {o.tension_element:.2f} V par élément")
                elif o.t - self.t_armement > self.r.duree_mission_max:
                    self._repli(o.t, cmds, "durée maximale de mission")
                else:
                    self._garder(o, cmds)
            if self.depart is None or self.cap is None or self.sol is None:
                self._relever_depart(o, au_sol=False)

        getattr(self, "_etat_" + self.etat.lower())(o, cmds)
        self._suivre_consigne(o, cmds)
        return cmds

    # ------------------------------------------------------- préparation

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
            if any(isinstance(e, Larguer) for e in self.plan):
                self._passer(SAISIE, o.t, cmds)
                cmds.append(Pince(lacher=False))
            else:
                self._passer(ARMEMENT, o.t, cmds)
            return
        if o.t - self.t_etat > self.r.delai_mode:
            self._passer(ECHEC, o.t, cmds, "mode GUIDED refusé")
            return
        if self._relancer(o.t):
            cmds.append(ChangerMode("GUIDED"))

    def _etat_saisie(self, o, cmds):
        # La pince part en position neutre (GRIP_NEUTRAL) au démarrage d'ArduPilot : on la
        # serre explicitement avant d'armer.
        if o.t - self.t_etat >= self.r.duree_saisie:
            self._passer(ARMEMENT, o.t, cmds, "pince serrée")

    def _etat_armement(self, o, cmds):
        if o.mode != "GUIDED":
            self._passer(REPRISE_MANUELLE, o.t, cmds, f"mode {o.mode} avant l'armement")
            return
        if o.arme:
            self.t_armement = o.t
            self._relever_depart(o, au_sol=True)
            self._passer(DECOLLAGE, o.t, cmds)
            # Décoller tout de suite : ArduPilot désarme après 10 s sans décollage.
            cmds.append(Decoller(self.r.hauteur_vol))
            self.t_demande = o.t
            return
        if o.t - self.t_etat > self.r.delai_armement:
            if self.t_demande >= self.t_etat:
                raison = "armement refusé (voir les messages de pré-armement)"
            elif o.defaut_vision:
                raison = f"/vision ne tourne pas ({o.defaut_vision}), armement non demandé"
            else:
                raison = "pas de position EKF fraîche, armement non demandé"
            self._passer(ECHEC, o.t, cmds, raison)
            return
        # Pas d'armement sans position fraîche : le point de décollage et la référence de hauteur
        # sont relevés à l'armement. Ni sans vision, si la mission vise un ArUco : le drone
        # décollerait pour chercher à l'aveugle.
        if o.position is not None and not o.defaut_vision and self._relancer(o.t):
            cmds.append(Armer())

    def _etat_decollage(self, o, cmds):
        h = self.hauteur(o)
        if h is not None and h >= 0.9 * self.r.hauteur_vol:
            self._etape_suivante(o, cmds, premiere=True)
            return
        if o.t - self.t_etat > self.r.delai_decollage:
            self._repli(o.t, cmds, "hauteur de vol non atteinte")
            return
        # cmd/takeoff perdu ou refusé : le répéter tant que le drone est au sol (sinon ArduPilot
        # désarme au bout de 10 s), jamais pendant la montée.
        if self._pose(o) and self._relancer(o.t):
            cmds.append(Decoller(self.r.hauteur_vol))

    def _etape_suivante(self, o, cmds, premiere=False):
        if not premiere:
            self.i_etape += 1
        e = self.etape
        if isinstance(e, PoserSurPlace):
            self._passer(STATIONNAIRE, o.t, cmds, f"étape {self.i_etape + 1}/{len(self.plan)} : "
                         "stationnaire au-dessus du point de décollage, puis posé")
            return
        ident = e.ident
        self.sens_balayage = 1
        if not e.chercher:
            action = "largage" if isinstance(e, Larguer) else "posé"
            self._passer(APPROCHE, o.t, cmds, f"étape {self.i_etape + 1}/{len(self.plan)} : "
                         f"centrage puis {action} sur l'ArUco {ident}, sans recherche")
            return
        self._passer(RECHERCHE, o.t, cmds, f"étape {self.i_etape + 1}/{len(self.plan)} : "
                     f"{'largage sur' if isinstance(e, Larguer) else 'posé sur'} l'ArUco {ident}")

    # --------------------------------------------------------- recherche

    def _etat_recherche(self, o, cmds):
        ident = self.etape.ident
        vz = self._vz_vers(o, self.r.hauteur_vol)
        if self._confirme(o, ident):
            cmds.append(ConsigneVitesse(0.0, 0.0, vz))
            self._passer(APPROCHE, o.t, cmds, f"ArUco {ident} confirmé")
            return
        if o.t - self.t_etat > self.r.duree_recherche_max:
            self._repli(o.t, cmds, f"ArUco {ident} non trouvé")
            return
        if o.position is None:
            cmds.append(ConsigneVitesse(0.0, 0.0, vz))
            return

        if ident in self.memoire:
            # Déjà vu : on y retourne. Si on y est (ou après delai_memoire) sans le voir, on balaie.
            if self.t_ralliement_memoire is None:
                self.t_ralliement_memoire = o.t
            mx, my = self.memoire[ident]
            ex, ey = mx - o.position.x, my - o.position.y
            if ((math.hypot(ex, ey) < 0.15 and o.t - self.t_etat > self.r.retour_recherche)
                    or o.t - self.t_ralliement_memoire > self.r.delai_memoire):
                del self.memoire[ident]
                self.t_ralliement_memoire = None
                cmds.append(Journal(f"ArUco {ident} absent de sa position mémorisée, balayage"))
            else:
                vx, vy = saturer(self.r.gain_xy * ex, self.r.gain_xy * ey, self.r.vitesse_recherche)
                cmds.append(ConsigneVitesse(vx, vy, vz))
                return
        else:
            self.t_ralliement_memoire = None

        if self.depart is None or self.cap is None:
            # Pose absente à l'armement et pas encore revenue : pas de ligne de balayage. On
            # tient la position ; duree_recherche_max borne l'attente.
            cmds.append(ConsigneVitesse(0.0, 0.0, vz))
            return

        # Balayage de la ligne du cap de décollage : aller, puis retour au départ.
        cx, cy = self.cap
        dx, dy = o.position.x - self.depart[0], o.position.y - self.depart[1]
        avance = dx * cx + dy * cy
        travers = -dx * cy + dy * cx
        if self.sens_balayage > 0 and avance >= self.r.distance_recherche_max:
            self.sens_balayage = -1
            cmds.append(Journal(f"ArUco {ident} non vu à {avance:.1f} m, retour vers le départ"))
        elif self.sens_balayage < 0 and avance <= 0.0:
            self._repli(o.t, cmds, f"ArUco {ident} non trouvé sur la ligne de balayage")
            return
        v = self.sens_balayage * self.r.vitesse_recherche
        corr = -self.r.gain_ligne * travers
        # Saturée comme le ralliement : sans borne, à 1 m de la ligne, la consigne montait à
        # 0,85 m/s. Loin de la ligne, le drone y revient donc avant d'avancer.
        vx, vy = saturer(v * cx - corr * cy, v * cy + corr * cx, self.r.vitesse_recherche)
        cmds.append(ConsigneVitesse(vx, vy, vz))

    # ------------------------------------------------------------ centrage

    def _centrer(self, o, ident, vz):
        """Consigne de centrage horizontal. Rend la distance, ou None si la cible est perdue."""
        e = self.ecart(o, ident)
        if e is None:
            cmds_vz = 0.0 if vz is None else vz
            return None, ConsigneVitesse(0.0, 0.0, cmds_vz)
        d = math.hypot(*e)
        if d < self.r.zone_morte:
            vx, vy = 0.0, 0.0
        else:
            vx, vy = saturer(self.r.gain_xy * e[0], self.r.gain_xy * e[1], self.r.vitesse_xy_max)
        return d, ConsigneVitesse(vx, vy, vz)

    def _cible_perdue(self, o, ident):
        me = o.mesures.get(ident)
        dernier = me.t_capture if me is not None else self.t_etat
        return o.t - max(dernier, self.t_etat) > self.r.retour_recherche

    def _vitesse_h(self, o):
        return o.vitesse.norme_horizontale() if o.vitesse is not None else float("inf")

    def _stable(self, o, condition, duree):
        if not condition:
            self.t_stable_depuis = None
            return False
        if self.t_stable_depuis is None:
            self.t_stable_depuis = o.t
        return o.t - self.t_stable_depuis >= duree

    def _sans_recherche(self):
        e = self.etape
        return isinstance(e, (Poser, Larguer)) and not e.chercher

    def _perdu(self, o, cmds, ident, texte):
        """Cible perdue : retour en RECHERCHE, ou LAND sur place si l'étape ne cherche pas."""
        if self._sans_recherche():
            self._repli(o.t, cmds, texte + ", pas de recherche dans cette mission")
        else:
            self._passer(RECHERCHE, o.t, cmds, texte)

    def _etat_approche(self, o, cmds):
        e = self.etape
        sans_recherche = self._sans_recherche()
        if sans_recherche and o.t - self.t_etat > self.r.delai_centrage:
            self._repli(o.t, cmds, f"centrage sur l'ArUco {e.ident} non tenu en "
                        f"{self.r.delai_centrage:.0f} s")
            return
        d, consigne = self._centrer(o, e.ident, self._vz_vers(o, self.r.hauteur_vol))
        cmds.append(consigne)
        if d is None:
            self.t_stable_depuis = None
            if self._cible_perdue(o, e.ident):
                vu = e.ident in o.mesures
                self._perdu(o, cmds, e.ident,
                            f"ArUco {e.ident} {'perdu' if vu else 'non vu après le décollage'}")
            return
        # Mission 4 : on tient le centrage plus longtemps, c'est la phase « se stabiliser ».
        duree = (self.r.duree_stationnaire if isinstance(e, Poser) and e.tenir_centrage
                 else self.r.duree_approche)
        if self._stable(o, d < self.r.seuil_approche and self._vitesse_h(o) < 0.2, duree):
            if isinstance(e, Larguer):
                self._passer(DESCENTE_LARGAGE, o.t, cmds, f"au-dessus de l'ArUco {e.ident}")
            elif e.methode == "A":
                self._passer(PRECISION_LANDING, o.t, cmds, f"au-dessus de l'ArUco {e.ident}")
            else:
                self._passer(DESCENTE, o.t, cmds, f"au-dessus de l'ArUco {e.ident}")

    # -------------------------------------------------------------- largage

    def _etat_descente_largage(self, o, cmds):
        ident = self.etape.ident
        e = self.ecart(o, ident)
        centre = e is not None and math.hypot(*e) < 2 * self.r.ecart_max
        # On ne descend que centré : sinon on corrige d'abord à hauteur constante.
        vz = (self._vz_vers(o, self.r.hauteur_largage, self.r.vitesse_descente) if centre
              else 0.0)
        d, consigne = self._centrer(o, ident, vz)
        cmds.append(consigne)
        if d is None:
            self.t_stable_depuis = None
            if self._cible_perdue(o, ident):
                self._perdu(o, cmds, ident, f"ArUco {ident} perdu pendant la descente")
            return
        h = self.hauteur(o)
        ok = (d < self.r.ecart_max and self._vitesse_h(o) < self.r.vitesse_max
              and h is not None and abs(h - self.r.hauteur_largage) < self.r.tolerance_hauteur)
        if self._stable(o, ok, self.r.duree_stable):
            self.largages += 1
            self._passer(LARGAGE, o.t, cmds,
                         f"centré à {d * 100:.0f} cm, {self._vitesse_h(o):.2f} m/s, h {h:.2f} m")
            cmds.append(Pince(lacher=True))

    def _etat_largage(self, o, cmds):
        cmds.append(ConsigneVitesse(0.0, 0.0, self._vz_vers(o, self.r.hauteur_largage)))
        if o.t - self.t_etat >= self.r.duree_apres_largage:
            self._passer(REMONTEE, o.t, cmds)

    def _etat_remontee(self, o, cmds):
        cmds.append(ConsigneVitesse(0.0, 0.0, self._vz_vers(o, self.r.hauteur_vol)))
        h = self.hauteur(o)
        if h is not None and abs(h - self.r.hauteur_vol) < self.r.tolerance_hauteur:
            self._etape_suivante(o, cmds)
        elif o.t - self.t_etat > self.r.delai_decollage:
            self._etape_suivante(o, cmds)       # hauteur imparfaite : on continue quand même

    # --------------------------------------------------- stationnaire (mission 3)

    def _etat_stationnaire(self, o, cmds):
        # Consigne de vitesse vers le point de décollage, à la hauteur de vol. Raison : même
        # type de consigne que le reste de la mission, republiée à chaque pas (GUID_TIMEOUT).
        # Elle se fie à la position EKF : si le flow ne voit rien, la position reste figée
        # et le drone peut dériver sans correction (vol du log 74).
        vz = self._vz_vers(o, self.r.hauteur_vol)
        vx = vy = 0.0
        if o.position is not None and self.depart is not None:
            ex, ey = self.depart[0] - o.position.x, self.depart[1] - o.position.y
            if math.hypot(ex, ey) >= self.r.zone_morte:
                vx, vy = saturer(self.r.gain_xy * ex, self.r.gain_xy * ey, self.r.vitesse_xy_max)
        cmds.append(ConsigneVitesse(vx, vy, vz))
        if o.t - self.t_etat >= self.r.duree_stationnaire:
            ecart = ""
            if o.position is not None and self.depart is not None:
                d = math.hypot(self.depart[0] - o.position.x, self.depart[1] - o.position.y)
                ecart = f", à {d * 100:.0f} cm du départ selon l'EKF"
            # Pas de cause de repli : un posé ici compte comme mission réussie.
            self._passer(ATTERRISSAGE, o.t, cmds,
                         f"stationnaire de {self.r.duree_stationnaire:.0f} s fini{ecart}")

    # ----------------------------------------------------------------- posé

    def _etat_precision_landing(self, o, cmds):
        # ArduPilot centre et pose à partir des LANDING_TARGET relayés par le nœud. Le relais
        # vient de s'ouvrir : on tient le centrage le temps que son filtre s'initialise.
        if o.mode != "LAND" and o.t - self.t_etat < self.r.duree_acquisition:
            _, consigne = self._centrer(o, self.etape.ident, self._vz_vers(o, self.r.hauteur_vol))
            cmds.append(consigne)
            return
        if o.mode != "LAND" and self._relancer(o.t):
            cmds.append(ChangerMode("LAND"))

    def _etat_descente(self, o, cmds):
        ident = self.etape.ident
        h = self.hauteur(o)
        if h is not None and h <= self.r.hauteur_finale:
            self._passer(ATTERRISSAGE, o.t, cmds, f"sous {self.r.hauteur_finale:.2f} m")
            return
        e = self.ecart(o, ident)
        centre = e is not None and math.hypot(*e) < 2 * self.r.ecart_max
        d, consigne = self._centrer(o, ident, -self.r.vitesse_descente if centre else 0.0)
        cmds.append(consigne)
        if d is None and self._cible_perdue(o, ident):
            self._perdu(o, cmds, ident, f"ArUco {ident} perdu pendant la descente")

    def _etat_atterrissage(self, o, cmds):
        if (self.lacet_a_plat is not None and o.mode == "GUIDED"
                and (self._pose(o) or o.t - self.t_etat < DUREE_A_PLAT_MAX)):
            cmds.append(DescenteAPlat(self.lacet_a_plat))
            # En GUIDED, ArduPilot ne désarme pas dès qu'il se voit posé, contrairement à LAND.
            # En vol, il refuse cet ordre.
            if self._pose(o) and self._relancer(o.t):
                cmds.append(Desarmer())
        elif o.mode != "LAND" and self._relancer(o.t):
            cmds.append(ChangerMode("LAND"))

    # ----------------------------------------------------------- annulation

    def _etat_annulation(self, o, cmds):
        """Annulation demandée en ARMEMENT : désarmer si l'armement a pris, puis s'arrêter.

        Un Armer parti avant la demande peut prendre effet après, et l'armement n'est vu qu'au
        HEARTBEAT suivant. On ne conclut donc ANNULEE qu'après avoir vu le drone désarmé, liaison
        tenue, pendant `attente_annulation`. Vu armé en GUIDED : désarmement demandé, répété
        toutes les `periode_demande`. Vu armé dans un autre mode : le pilote ou un failsafe a la
        main, on ne lui envoie rien."""
        if not o.connecte:
            self.t_desarme_depuis = None          # état périmé : on ne conclut rien
        elif not o.arme:
            if self.t_desarme_depuis is None:
                self.t_desarme_depuis = o.t
            if o.t - self.t_desarme_depuis >= self.r.attente_annulation:
                self._passer(ANNULEE, o.t, cmds, "annulée par l'opérateur avant le décollage")
                return
        else:
            self.t_desarme_depuis = None
            if o.mode != "GUIDED":
                self._passer(REPRISE_MANUELLE, o.t, cmds, f"mode {o.mode} pendant l'annulation")
                return
            if self._relancer(o.t):
                cmds.append(Desarmer())
        if o.t - self.t_etat > self.r.delai_armement:
            self._passer(ECHEC, o.t, cmds, "annulation : désarmement non confirmé, "
                         "désarmer à la radio")
