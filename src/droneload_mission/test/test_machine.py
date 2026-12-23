import math
import random
import re

import pytest

from droneload_mission import machine as m
from droneload_mission.geometrie import Vecteur

from simulateur import Scenario, Simulateur

CAMERA = Vecteur(0.10, 0.0, -0.07)


def reglages():
    return m.Reglages(position_camera=CAMERA)


def transitions(sim):
    return [t.split(" → ")[1].split(" :")[0] for _, t in sim.journal if " → " in t]


def textes(sim):
    return [t for _, t in sim.journal]


def aruco_aleatoire(rng, n):
    """ArUco entre 1 et 2 m devant, ±0,5 m sur le côté, espacés d'au moins 0,5 m."""
    while True:
        pts = [(rng.uniform(1.0, 2.0), rng.uniform(-0.5, 0.5)) for _ in range(n)]
        if n == 1 or ((pts[0][0] - pts[1][0]) ** 2 + (pts[0][1] - pts[1][1]) ** 2) ** 0.5 > 0.5:
            return pts


# --------------------------------------------------------------- mission 1

@pytest.mark.parametrize("methode", ["A", "B"])
def test_mission1_dix_poses(methode):
    """Critère de P4-04 : au moins 9 posés sur 10 à 20 cm ou moins, ArUco entre 1 et 2 m."""
    rng = random.Random(1)
    erreurs = []
    for graine in range(10):
        (a,) = aruco_aleatoire(rng, 1)
        sim = Simulateur(reglages(), m.plan_mission(1, methode), Scenario(aruco={0: a}), graine)
        sim.executer()
        assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, textes(sim)
        erreurs.append(sim.erreur(0))
    assert sum(e <= 0.20 for e in erreurs) >= 9, erreurs


def test_mission1_sequence():
    sim = Simulateur(reglages(), m.plan_mission(1), Scenario(aruco={0: (1.8, 0.2)}), 0).executer()
    assert transitions(sim) == ["ORIGINE", "GUIDED", "ARMEMENT", "DECOLLAGE", "RECHERCHE",
                                "APPROCHE", "PRECISION_LANDING", "TERMINEE"]
    # Hors du champ au décollage (1,8 m devant) : le drone a dû avancer pour le voir.
    assert not any(isinstance(c, m.Pince) for _, c in sim.commandes)


def test_decollage_a_1m5_juste_apres_armement():
    sim = Simulateur(reglages(), m.plan_mission(1), Scenario(), 0).executer()
    t_arme = next(t for t, c in sim.commandes if isinstance(c, m.Armer))
    dec = next((t, c) for t, c in sim.commandes if isinstance(c, m.Decoller))
    assert dec[0] - t_arme < 1.0 and dec[1].hauteur == 1.5


# --------------------------------------------------------------- mission 2

@pytest.mark.parametrize("methode", ["A", "B"])
def test_mission2_dix_missions(methode):
    """ArUco 0 sous le drone et ArUco 1 collé à côté : largage et posé sans recherche."""
    rng = random.Random(2)
    for graine in range(10):
        a0 = (rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15))
        angle = rng.uniform(0.0, 2 * math.pi)
        dist = rng.uniform(0.25, 0.35)
        a1 = (a0[0] + dist * math.cos(angle), a0[1] + dist * math.sin(angle))
        sim = Simulateur(reglages(), m.plan_mission(2, methode),
                         Scenario(aruco={1: a1, 0: a0}), graine).executer()
        assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, (a1, a0, textes(sim))
        assert "RECHERCHE" not in transitions(sim)
        assert len(sim.largages) == 1
        x, y, z = sim.largages[0]
        assert sim.erreur(1, (x, y)) <= 0.10, (a1, a0, sim.erreur(1, (x, y)))
        assert abs(z - 1.0) <= 0.15
        assert sim.erreur(0) <= 0.20, (a1, a0, sim.erreur(0))


def test_mission2_sequence_et_pince():
    sim = Simulateur(reglages(), m.plan_mission(2),
                     Scenario(aruco={0: (0.0, 0.0), 1: (0.30, 0.0)}), 0).executer()
    assert transitions(sim) == [
        "ORIGINE", "GUIDED", "SAISIE", "ARMEMENT", "DECOLLAGE",
        "APPROCHE", "DESCENTE_LARGAGE", "LARGAGE", "REMONTEE",
        "APPROCHE", "PRECISION_LANDING", "TERMINEE"]
    pinces = [(t, c.lacher) for t, c in sim.commandes if isinstance(c, m.Pince)]
    t_arme = next(t for t, c in sim.commandes if isinstance(c, m.Armer))
    assert pinces[0][1] is False and pinces[0][0] < t_arme      # serrée avant l'armement
    assert [lacher for _, lacher in pinces] == [False, True]    # un seul largage
    # Precision landing seulement sur l'ArUco 0 : jamais l'ArUco 1 relayé à la Pixhawk. Relais
    # ouvert à l'entrée de PRECISION_LANDING, coupé à la sortie.
    suivis = [c.ident for _, c in sim.commandes if isinstance(c, m.SuivreCible)]
    assert suivis == [0, None]


def test_mission2_aruco0_retrouve_par_la_memoire():
    """L'ArUco 0, vu pendant l'approche de l'ArUco 1, hors du champ après la remontée."""
    sim = Simulateur(reglages(), [m.Larguer(1), m.Poser(0)],
                     Scenario(aruco={1: (2.0, 0.0), 0: (1.0, 0.0)}), 4).executer()
    assert sim.machine.reussie and sim.erreur(0) <= 0.20
    assert 0 in sim.machine.memoire


def test_mission2_aruco1_jamais_vu_pose_sur_place_sans_larguer():
    sim = Simulateur(reglages(), m.plan_mission(2), Scenario(visibles=False), 0).executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie, textes(sim)
    assert "RECHERCHE" not in transitions(sim)
    assert len(sim.largages) == 0
    assert math.hypot(sim.pos.x, sim.pos.y) < 0.05


def test_mission2_aruco1_perdu_pendant_descente_pose_sans_larguer():
    sim = Simulateur(reglages(), m.plan_mission(2),
                     Scenario(aruco={0: (0.0, 0.0), 1: (0.30, 0.0)}), 0)
    while sim.machine.etat != m.DESCENTE_LARGAGE:
        sim.executer(duree=sim.t + 0.05)
    sim.s.visibles = False
    sim.executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie, textes(sim)
    assert "RECHERCHE" not in transitions(sim)
    assert len(sim.largages) == 0


def test_mission2_aruco0_perdu_apres_largage_pose_sur_place():
    sim = Simulateur(reglages(), m.plan_mission(2),
                     Scenario(aruco={0: (0.0, 0.0), 1: (0.30, 0.0)}), 0)
    while sim.machine.etat != m.REMONTEE:
        sim.executer(duree=sim.t + 0.05)
    sim.s.visibles = False
    sim.executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie, textes(sim)
    assert "RECHERCHE" not in transitions(sim)
    assert len(sim.largages) == 1


# ----------------------------------------------------------- cas dégradés

@pytest.mark.parametrize("plan", [m.plan_mission(1), [m.Larguer(1), m.Poser(0)]])
def test_aruco_jamais_vu_balayage_puis_pose(plan):
    sim = Simulateur(reglages(), plan, Scenario(visibles=False), 0).executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie
    assert any("retour vers le départ" in t for t in textes(sim))
    assert "non trouvé" in sim.machine.raison
    assert abs(sim.pos.x) < 0.3 and abs(sim.pos.y) < 0.3      # revenu au point de décollage
    assert not any(isinstance(c, m.Pince) and c.lacher for _, c in sim.commandes)


def test_aruco_trop_loin():
    sim = Simulateur(reglages(), m.plan_mission(1), Scenario(aruco={0: (4.5, 0.0)}), 0).executer()
    assert not sim.machine.reussie


@pytest.mark.parametrize("mission", [1, 2])
def test_reprise_par_le_pilote(mission):
    aruco = {0: (0.0, 0.0), 1: (0.30, 0.0)} if mission == 2 else {0: (1.5, 0.0)}
    sim = Simulateur(reglages(), m.plan_mission(mission),
                     Scenario(aruco=aruco, mode_pilote_a=8.0), 0).executer()
    assert sim.machine.etat == m.REPRISE_MANUELLE
    t_fin = max(t for t, c in sim.commandes if isinstance(c, m.Journal))
    assert not [c for t, c in sim.commandes if t > t_fin]


def test_perte_de_liaison():
    sim = Simulateur(reglages(), m.plan_mission(2),
                     Scenario(aruco={0: (0.0, 0.0), 1: (0.30, 0.0)}, coupure_liaison_a=8.0), 0)
    sim.executer(duree=40)
    assert sim.machine.etat == m.PERTE_LIAISON


def test_batterie_faible_atterrit_sans_larguer():
    sim = Simulateur(reglages(), m.plan_mission(2),
                     Scenario(aruco={0: (0.0, 0.0), 1: (0.30, 0.0)}, batterie_faible_a=6.0), 0).executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie
    assert "batterie" in sim.machine.raison


def test_aruco1_cache_pendant_la_descente():
    """ArUco 1 caché 5 s pendant la descente vers 1 m : retour en recherche, puis largage."""
    sim = Simulateur(reglages(), [m.Larguer(1), m.Poser(0)],
                     Scenario(aruco={1: (1.4, 0.2), 0: (1.9, -0.3)}), 3)
    cache = {"debut": None}
    original = sim.vues

    def vues():
        if sim.machine.etat == m.DESCENTE_LARGAGE and cache["debut"] is None:
            cache["debut"] = sim.t
        v = original()
        if cache["debut"] is not None and sim.t - cache["debut"] < 5.0:
            v.pop(1, None)
        return v
    sim.vues = vues
    sim.executer()
    assert sim.machine.reussie
    assert any("perdu pendant la descente" in t for t in textes(sim))
    assert sim.erreur(1, sim.largages[0]) <= 0.10


def test_drone_deja_arme_refuse():
    sim = Simulateur(reglages(), m.plan_mission(1), Scenario(), 0)
    sim.arme = True
    sim.executer(duree=5)
    assert sim.machine.etat == m.ECHEC


def test_plan_invalide():
    with pytest.raises(ValueError):
        m.Machine(reglages(), [m.Larguer(1)])
    with pytest.raises(ValueError):
        m.plan_mission(5)


# ------------------------------------------------- mission 3 : posé sur place

def test_mission3_sequence_sans_vision():
    """Décollage, stationnaire, LAND sur place. Aucune consigne de cible, aucune pince."""
    sim = Simulateur(reglages(), m.plan_mission(3), Scenario(), 0).executer()
    assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, textes(sim)
    assert transitions(sim) == ["ORIGINE", "GUIDED", "ARMEMENT", "DECOLLAGE", "STATIONNAIRE",
                                "ATTERRISSAGE", "TERMINEE"]
    assert sim.id_suivi is None
    assert not any(isinstance(c, m.Pince) for _, c in sim.commandes)
    assert math.hypot(sim.pos.x, sim.pos.y) < 0.05


def test_mission3_stationnaire_duree_et_hauteur():
    r = reglages()
    sim = Simulateur(r, m.plan_mission(3), Scenario(), 0).executer()
    j = dict((t.split(" → ")[1].split(" :")[0], ts) for ts, t in sim.journal if " → " in t)
    assert j["ATTERRISSAGE"] - j["STATIONNAIRE"] == pytest.approx(r.duree_stationnaire, abs=0.1)


def test_mission3_ramene_au_depart_apres_derive():
    """Une dérive pendant le décollage est corrigée vers le point de décollage (selon l'EKF)."""
    sim = Simulateur(reglages(), m.plan_mission(3), Scenario(), 0)
    while sim.machine.etat != m.STATIONNAIRE:
        sim.executer(duree=sim.t + 0.05)
    sim.pos = Vecteur(sim.pos.x + 0.5, sim.pos.y - 0.3, sim.pos.z)
    sim.executer()
    assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, textes(sim)
    assert math.hypot(sim.pos.x, sim.pos.y) < 0.15


@pytest.mark.parametrize("cas", ["pilote", "batterie", "liaison"])
def test_mission3_securites(cas):
    s = {"pilote": Scenario(mode_pilote_a=8.0), "batterie": Scenario(batterie_faible_a=6.0),
         "liaison": Scenario(coupure_liaison_a=8.0)}[cas]
    sim = Simulateur(reglages(), m.plan_mission(3), s, 0).executer(duree=60)
    attendu = {"pilote": m.REPRISE_MANUELLE, "batterie": m.TERMINEE, "liaison": m.PERTE_LIAISON}
    assert sim.machine.etat == attendu[cas], textes(sim)
    assert not sim.machine.reussie


# --------------------------------------- mission 4 : posé sur l'ArUco 0, sans recherche

@pytest.mark.parametrize("methode", ["A", "B"])
def test_mission4_dix_poses(methode):
    """ArUco 0 sous le drone au décollage, à 15 cm près : posé à 20 cm ou moins, sans recherche."""
    rng = random.Random(2)
    erreurs = []
    for graine in range(10):
        a = (rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15))
        sim = Simulateur(reglages(), m.plan_mission(4, methode), Scenario(aruco={0: a}), graine)
        sim.executer()
        assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, textes(sim)
        assert "RECHERCHE" not in transitions(sim)
        erreurs.append(sim.erreur(0))
    assert sum(e <= 0.20 for e in erreurs) >= 9, erreurs


def test_mission4_sequence():
    sim = Simulateur(reglages(), m.plan_mission(4), Scenario(aruco={0: (0.0, 0.0)}), 0).executer()
    assert transitions(sim) == ["ORIGINE", "GUIDED", "ARMEMENT", "DECOLLAGE", "APPROCHE",
                                "PRECISION_LANDING", "TERMINEE"], textes(sim)


def test_mission4_aruco_jamais_vu_pose_sur_place():
    sim = Simulateur(reglages(), m.plan_mission(4), Scenario(visibles=False), 0).executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie, textes(sim)
    assert "RECHERCHE" not in transitions(sim)
    assert "non vu" in sim.machine.raison
    assert math.hypot(sim.pos.x, sim.pos.y) < 0.05


def test_mission4_aruco_perdu_pendant_descente_b():
    sim = Simulateur(reglages(), m.plan_mission(4, "B"), Scenario(aruco={0: (0.0, 0.0)}), 0)
    while sim.machine.etat != m.DESCENTE:
        sim.executer(duree=sim.t + 0.05)
    sim.s.visibles = False
    sim.executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie, textes(sim)
    assert "RECHERCHE" not in transitions(sim)
    assert "perdu" in sim.machine.raison


def test_mission4_centrage_jamais_tenu():
    """Cible trop bruitée pour tenir 20 cm : LAND sur place après delai_centrage."""
    r = reglages()
    sim = Simulateur(r, m.plan_mission(4), Scenario(aruco={0: (0.0, 0.0)}, bruit=0.5), 0).executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie, textes(sim)
    assert "non tenu" in sim.machine.raison


def test_mission4_tient_le_centrage_avant_de_descendre():
    r = reglages()
    sim = Simulateur(r, m.plan_mission(4), Scenario(aruco={0: (0.1, 0.1)}), 0).executer()
    j = dict((t.split(" → ")[1].split(" :")[0], ts) for ts, t in sim.journal if " → " in t)
    assert j["PRECISION_LANDING"] - j["APPROCHE"] >= r.duree_stationnaire


def test_plans_missions():
    assert m.plan_mission(1) == [m.Poser(0, "A")]
    assert m.plan_mission(2, "B") == [m.Larguer(1, chercher=False), m.Poser(0, "B", chercher=False)]
    assert m.plan_mission(4) == [m.Poser(0, "A", chercher=False, tenir_centrage=True)]


# --------------------------------- non-régression dérive GUIDED (logs 74/79)

def _machine_en_recherche(r=None):
    """Amène une machine de mission 1 jusqu'en RECHERCHE, cap Est (0 rad), départ (0, 0)."""
    r = r or reglages()
    machine = m.Machine(r, m.plan_mission(1))
    att = (0.0, 0.0, 0.0, 1.0)
    etapes = [
        m.Observation(t=0.0, connecte=True, demarrage=True),
        m.Observation(t=0.1, connecte=True, origine_recue=True, position=Vecteur(0.0, 0.0, 0.0)),
        m.Observation(t=0.2, connecte=True, mode="GUIDED", position=Vecteur(0.0, 0.0, 0.0)),
        m.Observation(t=0.3, connecte=True, arme=True, mode="GUIDED",
                      position=Vecteur(0.0, 0.0, 0.0), attitude=att),
        m.Observation(t=1.0, connecte=True, arme=True, mode="GUIDED",
                      position=Vecteur(0.0, 0.0, 1.5), attitude=att, hauteur_telemetre=1.5),
    ]
    for o in etapes:
        machine.pas(o)
    assert machine.etat == m.RECHERCHE
    return machine, att


def test_detection_isolee_ne_detourne_pas_la_recherche():
    """Une détection isolée (< duree_confirmation) ne doit ni mémoriser ni faire reculer."""
    machine, att = _machine_en_recherche()
    # Cible entrevue une seule trame derrière à droite : ne doit pas détourner le balayage.
    me = m.Mesure(Vecteur(-0.5, -0.4, -1.5), t_capture=1.2, attitude=att,
                  position=Vecteur(0.2, 0.0, 1.5))
    cmds = machine.pas(m.Observation(
        t=1.2, connecte=True, arme=True, mode="GUIDED",
        position=Vecteur(0.2, 0.0, 1.5), attitude=att, hauteur_telemetre=1.5,
        mesures={0: me}))
    assert 0 not in machine.memoire
    vit = [c for c in cmds if isinstance(c, m.ConsigneVitesse)][-1]
    assert vit.vx > 0.2


@pytest.mark.parametrize("duree_confirmation", [0.5, 0.3])
def test_detection_isolee_ne_confirme_pas_en_vieillissant(duree_confirmation):
    """Une unique image restée dans o.mesures jusqu'à perte_cible ne doit pas déclencher APPROCHE."""
    r = m.Reglages(position_camera=CAMERA, duree_confirmation=duree_confirmation, perte_cible=0.5)
    machine, att = _machine_en_recherche(r)
    fausse = m.Mesure(Vecteur(0.4, -0.2, -1.5), t_capture=1.2, attitude=att,
                      position=Vecteur(0.2, 0.0, 1.5))
    # /vision ne publie rien quand elle ne voit plus rien : NoeudMission conserve la dernière
    # mesure reçue. On balaie tous les pas jusqu'au-delà de perte_cible (dont t = 1,70 s pile).
    for k in range(16):
        t = round(1.2 + k * 0.05, 4)
        machine.pas(m.Observation(
            t=t, connecte=True, arme=True, mode="GUIDED",
            position=Vecteur(0.2 + 0.01 * k, 0.0, 1.5), attitude=att, hauteur_telemetre=1.5,
            mesures={0: fausse}))
        assert machine.etat == m.RECHERCHE, f"fausse confirmation à t={t}"
        assert 0 not in machine.memoire

    # De vraies captures successives espacées d'au moins duree_confirmation confirment la cible.
    pos = Vecteur(0.6, 0.0, 1.5)
    n_pas = int(round(duree_confirmation / 0.05)) + 1
    for k in range(n_pas):
        t = round(2.5 + k * 0.05, 4)
        vraie = m.Mesure(Vecteur(0.3, 0.0, -1.5), t_capture=t, attitude=att, position=pos)
        machine.pas(m.Observation(
            t=t, connecte=True, arme=True, mode="GUIDED",
            position=pos, attitude=att, hauteur_telemetre=1.5, mesures={0: vraie}))
    assert machine.etat == m.APPROCHE



def test_memoire_ne_derive_pas_sur_pose_figee():
    """Répéter une même capture avec o.position figée ne doit pas faire reculer memoire[0]."""
    r = reglages()
    machine, att = _machine_en_recherche(r)
    pos = Vecteur(0.5, 0.0, 1.5)
    # Confirmation sur duree_confirmation (0,5 s) pour autoriser la mémorisation.
    for k in range(12):
        t = 2.0 + k * 0.05
        me = m.Mesure(Vecteur(0.4, 0.0, -1.5), t_capture=t, attitude=att, position=pos)
        machine.pas(m.Observation(
            t=t, connecte=True, arme=True, mode="GUIDED", position=pos,
            vitesse=Vecteur(0.0, 0.0, 0.0), attitude=att, hauteur_telemetre=1.5,
            mesures={0: me}))
    assert 0 in machine.memoire
    memo_initiale = machine.memoire[0]
    derniere_me = m.Mesure(Vecteur(0.4, 0.0, -1.5), t_capture=2.55, attitude=att)
    for k in range(1, 9):
        machine.pas(m.Observation(
            t=2.55 + k * 0.05, connecte=True, arme=True, mode="GUIDED", position=pos,
            vitesse=Vecteur(-0.5, 0.3, 0.0), attitude=att, hauteur_telemetre=1.5,
            mesures={0: derniere_me}))
    assert machine.memoire[0] == memo_initiale


def test_memoire_utilise_position_a_la_capture():
    """Mesure.position prime sur o.position pour éviter le décalage quand la pose retarde."""
    machine, att = _machine_en_recherche()
    machine._passer(m.APPROCHE, 2.0, [])
    me = m.Mesure(Vecteur(0.3, 0.0, -1.5), t_capture=2.05, attitude=att,
                  position=Vecteur(1.0, 2.0, 1.5))
    machine.pas(m.Observation(
        t=2.1, connecte=True, arme=True, mode="GUIDED",
        position=Vecteur(5.0, 5.0, 1.5), vitesse=Vecteur(0.0, 0.0, 0.0),
        attitude=att, hauteur_telemetre=1.5, mesures={0: me}))
    assert machine.memoire[0] == pytest.approx((1.3, 2.0), abs=0.05)


def test_memoire_expire_si_position_ekf_figee():
    """Si la position EKF reste figée plus de delai_memoire, la mémoire est oubliée."""
    r = reglages()
    machine, att = _machine_en_recherche(r)
    machine.memoire[0] = (1.0, 0.0)
    pos_figee = Vecteur(0.0, 0.0, 1.5)
    journaux = []
    t = 2.0
    while t <= 2.0 + r.delai_memoire + 0.2:
        cmds = machine.pas(m.Observation(
            t=t, connecte=True, arme=True, mode="GUIDED", position=pos_figee,
            attitude=att, hauteur_telemetre=1.5))
        journaux.extend(c.texte for c in cmds if isinstance(c, m.Journal))
        t += 0.2
    assert 0 not in machine.memoire
    assert any("absent de sa position mémorisée" in txt for txt in journaux)
    vit = [c for c in cmds if isinstance(c, m.ConsigneVitesse)][-1]
    assert vit.vx > 0.2


# ------------------------------------------- outils des tests du lot du 14/12

ATT = (0.0, 0.0, 0.0, 1.0)          # lacet 0 : cap Est en ENU
P0 = Vecteur(0.0, 0.0, 0.0)


def _vol(t, **kw):
    """Observation d'un drone connecté en GUIDED ; les autres champs en mots-clés."""
    base = dict(connecte=True, mode="GUIDED")
    base.update(kw)
    return m.Observation(t=t, **base)


def _machine_en_armement(mission=1, r=None):
    """Machine passée par ORIGINE et GUIDED, en ARMEMENT, aucun Armer encore envoyé."""
    r = r or reglages()
    machine = m.Machine(r, m.plan_mission(mission))
    machine.pas(m.Observation(t=0.0, connecte=True, demarrage=True))
    machine.pas(m.Observation(t=0.1, connecte=True, origine_recue=True, position=P0))
    machine.pas(_vol(0.2, position=P0))
    if machine.etat == m.SAISIE:
        machine.pas(_vol(0.2 + r.duree_saisie, position=P0))
    assert machine.etat == m.ARMEMENT
    return machine


def _types(cmds):
    return [type(c) for c in cmds]


# ------------------------ point 2 : /mission/atterrir avant le décollage

def test_atterrir_avant_armement_annule_sans_rien_envoyer():
    for etat_vise in (m.ATTENTE, m.ORIGINE, m.GUIDED, m.SAISIE):
        machine = m.Machine(reglages(), m.plan_mission(2 if etat_vise == m.SAISIE else 1))
        obs = [m.Observation(t=0.0, connecte=True, demarrage=True),
               m.Observation(t=0.1, connecte=True, origine_recue=True, position=P0),
               _vol(0.2, position=P0)]
        for o in obs:
            if machine.etat == etat_vise:
                break
            machine.pas(o)
        assert machine.etat == etat_vise
        acceptee, texte, cmds = machine.forcer_atterrissage(0.3)
        assert acceptee and machine.etat == m.ANNULEE, (etat_vise, texte)
        assert machine.etat in m.FINAUX and not machine.reussie
        # Plus rien n'est envoyé, même drone armé par la suite.
        apres = machine.pas(_vol(0.4, arme=True, position=P0, attitude=ATT))
        assert apres == []


def test_annulation_en_armement_desarme_si_l_armement_prend_apres():
    """Armer parti, annulation, puis armed=True n'arrive qu'au HEARTBEAT suivant."""
    r = reglages()
    machine = _machine_en_armement(r=r)
    assert m.Armer in _types(machine.pas(_vol(0.3, position=P0, attitude=ATT)))
    acceptee, _, _ = machine.forcer_atterrissage(0.35)
    assert acceptee and machine.etat == m.ANNULATION
    envoyes = []
    t = 0.4
    while t < 1.27:                                   # HEARTBEAT pas encore arrivé
        envoyes += machine.pas(_vol(t, position=P0, attitude=ATT))
        t += 0.05
    assert machine.etat == m.ANNULATION               # pas de conclusion hâtive
    assert not [c for c in envoyes if not isinstance(c, m.Journal)]
    # L'armement apparaît : désarmement demandé tout de suite, puis toutes les 2 s.
    desarmements = []
    t = 1.3
    while t < 3.0:
        cmds = machine.pas(_vol(t, arme=True, position=P0, attitude=ATT))
        desarmements += [t for c in cmds if isinstance(c, m.Desarmer)]
        envoyes += cmds
        t += 0.05
    assert desarmements and desarmements[0] == pytest.approx(1.3)
    assert all(b - a >= r.periode_demande - 1e-6 for a, b in zip(desarmements, desarmements[1:]))
    # Désarmé : ANNULEE seulement après attente_annulation sans interruption.
    t_desarme = t
    while machine.etat == m.ANNULATION and t < 20.0:
        envoyes += machine.pas(_vol(t, position=P0, attitude=ATT))
        t += 0.05
    assert machine.etat == m.ANNULEE
    assert t - 0.05 - t_desarme == pytest.approx(r.attente_annulation, abs=0.06)
    assert not any(isinstance(c, (m.Armer, m.Decoller, m.ChangerMode)) for c in envoyes)


def test_annulation_sans_armement_conclut_apres_attente():
    r = reglages()
    machine = _machine_en_armement(r=r)
    machine.pas(_vol(0.3, position=P0, attitude=ATT))
    machine.forcer_atterrissage(0.35)
    cmds, t = [], 0.4
    while machine.etat == m.ANNULATION and t < 20.0:
        cmds += machine.pas(_vol(t, position=P0, attitude=ATT))
        t += 0.05
    assert machine.etat == m.ANNULEE
    assert t - 0.05 - 0.4 == pytest.approx(r.attente_annulation, abs=0.06)
    assert m.Desarmer not in _types(cmds)


def test_annulation_trou_de_liaison_ne_conclut_rien():
    """Un état MAVROS périmé ne compte pas comme « vu désarmé »."""
    r = reglages()
    machine = _machine_en_armement(r=r)
    machine.forcer_atterrissage(0.3)
    t = 0.35
    while t < 0.35 + r.attente_annulation + 1.0:
        machine.pas(_vol(t, connecte=False, position=P0))
        t += 0.05
    assert machine.etat == m.ANNULATION


def test_annulation_pilote_qui_reprend_arme():
    machine = _machine_en_armement()
    machine.forcer_atterrissage(0.3)
    cmds = machine.pas(_vol(0.4, arme=True, mode="LOITER", position=P0))
    assert machine.etat == m.REPRISE_MANUELLE
    assert m.Desarmer not in _types(cmds)


def test_annulation_desarmement_jamais_confirme():
    r = reglages()
    machine = _machine_en_armement(r=r)
    machine.forcer_atterrissage(0.3)
    t = 0.35
    while machine.etat == m.ANNULATION and t < 60.0:
        machine.pas(_vol(t, arme=True, position=P0))
        t += 0.05
    assert machine.etat == m.ECHEC and "radio" in machine.raison
    assert t - 0.3 == pytest.approx(r.delai_armement, abs=0.2)


def test_atterrir_refuse_si_fini_pose_ou_annulation_en_cours():
    for etat in (m.TERMINEE, m.ANNULEE, m.ECHEC, m.ATTERRISSAGE, m.PRECISION_LANDING,
                 m.ANNULATION):
        machine = m.Machine(reglages(), m.plan_mission(1))
        machine.etat = etat
        acceptee, texte, cmds = machine.forcer_atterrissage(5.0)
        assert not acceptee and machine.etat == etat and cmds == [], (etat, texte)


def test_atterrir_en_vol_pose_sur_place():
    machine, _ = _machine_en_recherche()
    acceptee, _, _ = machine.forcer_atterrissage(1.1)
    assert acceptee and machine.etat == m.ATTERRISSAGE
    assert machine.cause_repli == "demande de l'opérateur"


def test_annulation_simulateur_bout_en_bout():
    """Simulateur : Armer appliqué, annulation, Desarmer au sol, ANNULEE, jamais de décollage."""
    sim = Simulateur(reglages(), m.plan_mission(1), Scenario(), 0)
    while sim.machine.etat != m.ARMEMENT:
        sim.executer(duree=sim.t + 0.05)
    sim.executer(duree=sim.t + 0.05)                  # Armer envoyé et appliqué
    assert sim.arme and sim.machine.etat == m.ARMEMENT
    acceptee, _, cmds = sim.machine.forcer_atterrissage(sim.t)
    for c in cmds:
        sim.appliquer(c)
    assert acceptee
    sim.executer(duree=30.0)
    assert sim.machine.etat == m.ANNULEE, textes(sim)
    assert not sim.arme
    assert any(isinstance(c, m.Desarmer) for _, c in sim.commandes)
    assert not any(isinstance(c, m.Decoller) for _, c in sim.commandes)
    assert sim.pos.z == 0.0


# --------------------------------------------- point 3 : balayage borné

@pytest.mark.parametrize("travers", [0.5, 1.0, 2.0, -2.0])
def test_balayage_borne_a_vitesse_recherche(travers):
    r = reglages()
    machine, att = _machine_en_recherche(r)
    cmds = machine.pas(_vol(1.1, arme=True, position=Vecteur(0.5, travers, 1.5), attitude=att,
                            hauteur_telemetre=1.5))
    vit = [c for c in cmds if isinstance(c, m.ConsigneVitesse)][-1]
    assert math.hypot(vit.vx, vit.vy) <= r.vitesse_recherche + 1e-9
    assert vit.vy * travers < 0          # revient vers la ligne
    assert vit.vx >= 0.0                 # sans repartir vers le départ


# --------------------- point 5 : pose absente à l'armement, depart et cap

def test_pas_d_armement_sans_position_fraiche():
    r = reglages()
    machine = _machine_en_armement(r=r)
    cmds = []
    for k in range(10):
        cmds += machine.pas(_vol(0.3 + 0.1 * k))                     # pose périmée : None
    assert m.Armer not in _types(cmds)
    assert m.Armer in _types(machine.pas(_vol(1.4, position=P0, attitude=ATT)))


def test_echec_si_jamais_de_position_pour_armer():
    r = reglages()
    machine = _machine_en_armement(r=r)
    t = 0.3
    while machine.etat == m.ARMEMENT and t < 60.0:
        machine.pas(_vol(t))
        t += 0.1
    assert machine.etat == m.ECHEC and "position" in machine.raison


def test_depart_cap_et_sol_releves_quand_la_pose_revient():
    """Pose absente au moment où l'armement est vu : pas de TypeError, relevé au retour."""
    machine = _machine_en_armement()
    machine.pas(_vol(0.3, position=P0, attitude=ATT))                # Armer
    machine.pas(_vol(0.5, arme=True))                                # armé, pose périmée
    assert machine.etat == m.DECOLLAGE
    assert machine.depart is None and machine.cap is None and machine.sol is None
    machine.pas(_vol(0.6, arme=True, position=Vecteur(0.02, -0.01, 0.40), attitude=ATT,
                     hauteur_telemetre=0.40))
    assert machine.depart == (0.02, -0.01)
    assert machine.cap == pytest.approx((1.0, 0.0))
    assert machine.sol == pytest.approx(0.0)
    machine.pas(_vol(1.5, arme=True, position=Vecteur(0.02, -0.01, 1.5), attitude=ATT,
                     hauteur_telemetre=1.5))
    assert machine.etat == m.RECHERCHE
    cmds = machine.pas(_vol(1.6, arme=True, position=Vecteur(0.03, -0.01, 1.5), attitude=ATT,
                            hauteur_telemetre=1.5))
    vit = [c for c in cmds if isinstance(c, m.ConsigneVitesse)][-1]
    assert vit.vx > 0.2


def test_recherche_sur_place_sans_cap_puis_balayage():
    """Position revenue sans attitude : depart relevé, cap inconnu, le drone tient sa place."""
    r = reglages()
    machine = _machine_en_armement(r=r)
    machine.pas(_vol(0.3, position=P0, attitude=ATT))
    machine.pas(_vol(0.5, arme=True))
    machine.pas(_vol(1.5, arme=True, position=Vecteur(0.0, 0.0, 1.5), hauteur_telemetre=1.5))
    assert machine.etat == m.RECHERCHE and machine.cap is None
    t = 1.6
    while t < 3.0:
        cmds = machine.pas(_vol(t, arme=True, position=Vecteur(0.0, 0.0, 1.5),
                                hauteur_telemetre=1.5))
        vit = [c for c in cmds if isinstance(c, m.ConsigneVitesse)][-1]
        assert (vit.vx, vit.vy) == (0.0, 0.0)
        t += 0.1
    cmds = machine.pas(_vol(3.0, arme=True, position=Vecteur(0.0, 0.0, 1.5), attitude=ATT,
                            hauteur_telemetre=1.5))
    vit = [c for c in cmds if isinstance(c, m.ConsigneVitesse)][-1]
    assert vit.vx > 0.2


def test_recherche_sans_pose_tient_puis_repli():
    r = reglages()
    machine = _machine_en_armement(r=r)
    machine.pas(_vol(0.3, position=P0, attitude=ATT))
    machine.pas(_vol(0.5, arme=True))
    machine.pas(_vol(1.5, arme=True, hauteur_telemetre=1.5))
    assert machine.etat == m.RECHERCHE
    t = 1.6
    while machine.etat == m.RECHERCHE and t < 120.0:
        cmds = machine.pas(_vol(t, arme=True, hauteur_telemetre=1.5))
        for c in cmds:
            if isinstance(c, m.ConsigneVitesse):
                assert (c.vx, c.vy) == (0.0, 0.0)
        t += 0.1
    assert machine.etat == m.ATTERRISSAGE and "non trouvé" in machine.cause_repli


# ------------------------------- point 5 : PERTE_LIAISON sur l'âge réel

def test_perte_liaison_mesuree_depuis_le_dernier_etat_mavros():
    """Le nœud garde connecte vrai jusqu'à perte_liaison ; la machine mesure depuis l'état."""
    r = reglages()
    machine, att = _machine_en_recherche(r)
    t_etat = 1.0
    t, t_perte = 1.05, None
    while t < 1.0 + 2 * r.perte_liaison:
        o = _vol(t, arme=True, t_etat_mavros=t_etat, position=Vecteur(0.3, 0.0, 1.5),
                 attitude=att, hauteur_telemetre=1.5)
        o.connecte = t - t_etat <= r.perte_liaison
        machine.pas(o)
        if machine.etat == m.PERTE_LIAISON:
            t_perte = t
            break
        t += 0.05
    assert t_perte is not None
    assert r.perte_liaison < t_perte - t_etat <= r.perte_liaison + 0.05 + 1e-6
    assert t_perte - t_etat < 3.0                     # GUID_TIMEOUT de la config de référence


# ------------------------- point 9 : décollage relancé au sol seulement

def test_decollage_relance_au_sol_jamais_en_montee():
    r = reglages()
    machine = _machine_en_armement(r=r)
    machine.pas(_vol(0.3, position=P0, attitude=ATT))
    cmds = machine.pas(_vol(0.4, arme=True, position=P0, attitude=ATT, hauteur_telemetre=0.18))
    assert machine.etat == m.DECOLLAGE and _types(cmds).count(m.Decoller) == 1
    relances = []
    t = 0.45
    while t < 4.6:                                     # cmd/takeoff perdu : toujours au sol
        cmds = machine.pas(_vol(t, arme=True, position=P0, attitude=ATT, hauteur_telemetre=0.18))
        relances += [t for c in cmds if isinstance(c, m.Decoller)]
        t += 0.05
    assert len(relances) >= 1
    assert all(b - a >= r.periode_demande - 1e-6 for a, b in zip(relances, relances[1:]))
    montee = []
    while t < 12.0:                                    # au-dessus de 0,3 m : plus de relance
        h = min(0.35 + 0.1 * (t - 4.6), 1.2)
        cmds = machine.pas(_vol(t, arme=True, position=Vecteur(0.0, 0.0, h), attitude=ATT,
                                hauteur_telemetre=h))
        montee += [c for c in cmds if isinstance(c, m.Decoller)]
        t += 0.05
    assert montee == [] and machine.etat == m.DECOLLAGE


# -------------------------------- point 10 : sol aligné sur le télémètre

def test_sol_aligne_sur_le_telemetre_a_l_armement():
    machine = _machine_en_armement()
    machine.pas(_vol(0.3, position=Vecteur(0.0, 0.0, 0.30), attitude=ATT))
    machine.pas(_vol(0.4, arme=True, position=Vecteur(0.0, 0.0, 0.30), attitude=ATT,
                     hauteur_telemetre=0.18))
    assert machine.sol == pytest.approx(0.12)
    # Sans télémètre, la hauteur de secours vaut ce qu'il lirait, garde au sol comprise.
    assert machine.hauteur(m.Observation(t=1.0, position=Vecteur(0.0, 0.0, 1.62))) == \
        pytest.approx(1.5)


# --------------------- point 11 : écart compensé du déplacement depuis la capture

def test_ecart_compense_le_deplacement_depuis_la_capture():
    machine, att = _machine_en_recherche()
    me = m.Mesure(Vecteur(0.5, 0.0, -1.5), t_capture=2.0, attitude=att,
                  position=Vecteur(1.0, 0.0, 1.5))
    o = _vol(2.3, arme=True, position=Vecteur(1.2, 0.1, 1.5), attitude=att, mesures={0: me})
    ex, ey = machine._ecart_capture(o, 0)
    assert (ex, ey) == pytest.approx((0.5, 0.0))
    assert machine.ecart(o, 0) == pytest.approx((0.3, -0.1))
    # Sans position à la capture, ou sans position fraîche : pas de compensation.
    sans = m.Mesure(Vecteur(0.5, 0.0, -1.5), t_capture=2.0, attitude=att)
    o2 = _vol(2.3, arme=True, position=Vecteur(1.2, 0.1, 1.5), attitude=att, mesures={0: sans})
    assert machine.ecart(o2, 0) == pytest.approx((0.5, 0.0))
    o3 = _vol(2.3, arme=True, attitude=att, mesures={0: me})
    assert machine.ecart(o3, 0) == pytest.approx((0.5, 0.0))


# ------------------ mineur : exemption de _memoriser limitée à l'étape

def test_memoire_ignore_un_autre_aruco_isole_pendant_l_approche():
    machine = m.Machine(reglages(), m.plan_mission(2))            # étape 1 : Larguer(1)
    machine.t_armement, machine.sol = 0.0, 0.0
    machine.depart, machine.cap = (0.0, 0.0), (1.0, 0.0)
    machine._passer(m.APPROCHE, 2.0, [])
    pos = Vecteur(0.8, 0.0, 1.5)

    def vu(ident, t):
        me = m.Mesure(Vecteur(0.3, 0.2, -1.5), t_capture=t, attitude=ATT, position=pos)
        return _vol(t, arme=True, t_etat_mavros=t, position=pos, vitesse=Vecteur(0, 0, 0),
                    attitude=ATT, hauteur_telemetre=1.5, mesures={ident: me})

    machine.pas(vu(0, 2.05))                       # ArUco 0 isolé : pas l'ArUco de l'étape
    assert 0 not in machine.memoire
    machine.pas(vu(1, 2.10))                       # ArUco 1 suivi : retenu tout de suite
    assert 1 in machine.memoire


# ------------------------ point 1 : seuil batterie de /mission désactivable

def test_tension_atterrissage_nulle_laisse_la_batterie_a_ardupilot():
    r = m.Reglages(position_camera=CAMERA, tension_atterrissage=0.0)
    sim = Simulateur(r, m.plan_mission(1), Scenario(batterie_faible_a=6.0), 0).executer()
    assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, textes(sim)


# ------------------------------------ service /mission/reinitialiser

@pytest.mark.parametrize("etat", [
    m.ATTENTE, m.ORIGINE, m.GUIDED, m.SAISIE, m.ARMEMENT, m.DECOLLAGE,
    m.RECHERCHE, m.APPROCHE, m.ATTERRISSAGE, m.PRECISION_LANDING, m.ANNULATION,
])
def test_reinitialiser_refuse_hors_etats_finaux(etat):
    machine = m.Machine(reglages(), m.plan_mission(1))
    machine.etat = etat
    ok, _, cmds = machine.reinitialiser(m.Observation(t=5.0, connecte=True, arme=False))
    assert not ok and machine.etat == etat and cmds == []


@pytest.mark.parametrize("final", sorted(m.FINAUX))
def test_reinitialiser_refuse_si_arme_ou_deconnecte(final):
    for connecte, arme in ((False, False), (True, True), (False, True)):
        machine = m.Machine(reglages(), m.plan_mission(1))
        machine.etat = final
        ok, _, cmds = machine.reinitialiser(m.Observation(t=5.0, connecte=connecte, arme=arme))
        assert not ok and machine.etat == final and cmds == []


def test_reinitialiser_enchaine_deux_missions_2_completes():
    """Après une mission 2 réussie, réinitialiser remet tout à zéro et permet un second vol."""
    sim = Simulateur(reglages(), m.plan_mission(2),
                     Scenario(aruco={0: (0.0, 0.0), 1: (0.30, 0.0)}), 0).executer()
    assert sim.machine.etat == m.TERMINEE and sim.machine.reussie and not sim.arme
    assert sim.machine.largages == 1 and sim.machine.memoire

    ok, _, cmds = sim.machine.reinitialiser(sim.observation())
    for c in cmds:
        sim.appliquer(c)
    assert ok and sim.machine.etat == m.ATTENTE
    assert sim.machine.i_etape == 0 and sim.machine.largages == 0
    assert not sim.machine.reussie and sim.machine.raison == ""
    assert sim.machine.memoire == {} and sim.id_suivi is None

    # Second vol depuis la position d'atterrissage (sur l'ArUco 0) : retrouve 1 puis revient sur 0.
    sim.executer(duree=sim.t + 300.0)
    assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, textes(sim)
    assert sim.machine.largages == 1 and len(sim.largages) == 2
    assert sim.erreur(0) <= 0.20


# ==================================================== lot du 22/12 : sécurité

# ------------------- LANDING_TARGET relayé pendant PRECISION_LANDING seulement

class SimulateurRelais(Simulateur):
    """Vérifie à chaque pas que l'ArUco n'est relayé que pendant PRECISION_LANDING.

    Raison : avec PLND_ENABLED, ArduPilot suit la cible relayée dans tout LAND, y compris celui
    du pilote, de l'opérateur ou d'un repli (observé en SITL le 22/12)."""

    def dynamique(self, dt):
        en_pose = self.machine.etat == m.PRECISION_LANDING
        assert self.id_suivi == (self.machine.etape.ident if en_pose else None), self.machine.etat
        super().dynamique(dt)


def _jusqu_a(sim, etat):
    while sim.machine.etat != etat:
        assert sim.t < 100, textes(sim)
        sim.executer(duree=sim.t + 0.05)
    return sim


@pytest.mark.parametrize("mission, methode", [(1, "A"), (1, "B"), (2, "A"), (3, "A"), (4, "A"),
                                              (4, "B")])
def test_relais_seulement_en_precision_landing(mission, methode):
    # Mission 2 : ArUco en vue dès le décollage. Le test vaut donc avec ou sans recherche.
    aruco = {2: {1: (0.6, -0.2), 0: (0.2, 0.3)},
             4: {0: (0.1, 0.0)}}.get(mission, {1: (1.3, -0.3), 0: (1.9, 0.4)})
    sim = SimulateurRelais(reglages(), m.plan_mission(mission, methode), Scenario(aruco=aruco), 0)
    sim.executer()
    assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, textes(sim)
    relayes = {c.ident for _, c in sim.commandes if isinstance(c, m.SuivreCible)} - {None}
    assert relayes == ({0} if mission != 3 and methode == "A" else set())


@pytest.mark.parametrize("cause", ["operateur", "batterie"])
def test_repli_pendant_l_approche_descend_sur_place(cause):
    """ArUco en vue : le LAND de repli ne doit pas y emmener le drone."""
    sim = SimulateurRelais(reglages(), m.plan_mission(1), Scenario(aruco={0: (1.5, 0.0)}), 0)
    _jusqu_a(sim, m.APPROCHE)
    if cause == "operateur":
        acceptee, _, cmds = sim.machine.forcer_atterrissage(sim.t)
        assert acceptee
        for c in cmds:
            sim.appliquer(c)
    else:
        sim.s.batterie_faible_a = sim.t
    avant = sim.pos
    assert sim.erreur(0) > 0.5                 # assez loin pour voir un déplacement
    sim.executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie, textes(sim)
    assert math.hypot(sim.pos.x - avant.x, sim.pos.y - avant.y) < 0.15     # distance d'arrêt


@pytest.mark.parametrize("cas", ["pilote", "liaison", "desarme"])
def test_toute_sortie_de_precision_landing_coupe_le_relais(cas):
    sim = SimulateurRelais(reglages(), m.plan_mission(1), Scenario(aruco={0: (1.5, 0.0)}), 0)
    _jusqu_a(sim, m.PRECISION_LANDING)
    assert sim.id_suivi == 0
    if cas == "pilote":
        sim.mode = "LOITER"
    elif cas == "liaison":
        sim.s.coupure_liaison_a = sim.t
    else:
        sim.arme = False
    sim.executer(duree=sim.t + 5.0)
    attendu = {"pilote": m.REPRISE_MANUELLE, "liaison": m.PERTE_LIAISON, "desarme": m.ECHEC}
    assert sim.machine.etat == attendu[cas], textes(sim)
    assert sim.id_suivi is None


def test_cible_relayee_avant_l_ordre_land():
    """ArduPilot met 2 s à initialiser son filtre : le centrage est tenu en GUIDED d'ici là."""
    r = reglages()
    sim = SimulateurRelais(r, m.plan_mission(1), Scenario(aruco={0: (1.5, 0.2)}), 0).executer()
    t_relais = next(t for t, c in sim.commandes if isinstance(c, m.SuivreCible))
    t_land = next(t for t, c in sim.commandes if c == m.ChangerMode("LAND"))
    assert t_land - t_relais == pytest.approx(r.duree_acquisition, abs=0.1)
    consignes = [c for t, c in sim.commandes
                 if t_relais < t < t_land and isinstance(c, m.ConsigneVitesse)]
    assert len(consignes) >= 0.9 * r.duree_acquisition / 0.05      # une à chaque pas
    assert all(math.hypot(c.vx, c.vy) <= r.vitesse_xy_max + 1e-9 for c in consignes)


def test_cible_perdue_pendant_l_acquisition():
    """Plus de cible après l'ouverture du relais : arrêt sur place, puis LAND au même délai."""
    r = reglages()
    sim = SimulateurRelais(r, m.plan_mission(1), Scenario(aruco={0: (1.5, 0.0)}), 0)
    _jusqu_a(sim, m.PRECISION_LANDING)
    t_entree, sim.s.visibles = sim.t, False
    sim.executer()
    t_land = next(t for t, c in sim.commandes if c == m.ChangerMode("LAND"))
    assert t_land - t_entree == pytest.approx(r.duree_acquisition, abs=0.1)
    dernieres = [c for t, c in sim.commandes if isinstance(c, m.ConsigneVitesse)
                 and t_entree + r.perte_cible + 0.2 < t < t_land]
    assert dernieres and all(c.vx == c.vy == 0.0 for c in dernieres)
    assert sim.machine.etat == m.TERMINEE, textes(sim)


# ------------------------- garde : arrêter un drone qui s'éloigne de la cible (log 74)

PANNES = {
    "rotation fausse de 180": dict(erreur_rotation_deg=180.0),
    "rotation fausse de 90": dict(erreur_rotation_deg=90.0),
    "rotation fausse de -90": dict(erreur_rotation_deg=-90.0),
    "EKF fige": dict(ekf_fige_en=m.APPROCHE),
    "EKF fige et rotation fausse de 180 (log 74)": dict(ekf_fige_en=m.APPROCHE,
                                                        erreur_rotation_deg=180.0),
}


def _sim_garde(mission=1, aruco=None, seuil=0.30, graine=0, classe=Simulateur, methode="A", **kw):
    """Gains de mission.yaml et champ de la caméra orienté comme sur le drone."""
    r = reglages()
    r.gain_xy, r.vitesse_xy_max, r.glissement_max = 0.5, 0.20, seuil
    scenario = Scenario(aruco=aruco or {0: (1.5, 0.0)}, rotation_image_deg=90.0, **kw)
    return classe(r, m.plan_mission(mission, methode), scenario, graine)


def _eloignement_max(sim, duree=100.0):
    """Exécute la mission. Rend la plus grande distance au point de décollage, ou à celui où la
    position EKF s'est figée."""
    loin = 0.0
    while sim.machine.etat not in m.FINAUX and sim.t < duree:
        sim.executer(duree=sim.t + 0.05)
        d = sim.pos - (sim.pos_figee or Vecteur(0.0, 0.0, 0.0))
        loin = max(loin, math.hypot(d.x, d.y))
    return loin


@pytest.mark.parametrize("avant", [1.0, 1.5, 1.7, 1.9])
@pytest.mark.parametrize("panne", PANNES)
def test_garde_pose_sur_place_un_drone_qui_s_eloigne(panne, avant):
    sim = _sim_garde(aruco={0: (avant, 0.0)}, **PANNES[panne])
    loin = _eloignement_max(sim)
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie, textes(sim)
    assert "semble se déplacer" in sim.machine.raison or "position EKF" in sim.machine.raison
    assert loin < 2.5, textes(sim)


def test_garde_borne_le_balayage_si_l_ekf_est_fige():
    """Position figée : l'avance sur la ligne de balayage ne grandit jamais, le drone accélère."""
    sans = _sim_garde(seuil=0.0, visibles=False, ekf_fige_en=m.RECHERCHE)
    avec = _sim_garde(seuil=0.30, visibles=False, ekf_fige_en=m.RECHERCHE)
    assert _eloignement_max(sans) > 10.0
    assert _eloignement_max(avec) < 2.5
    assert "position EKF" in avec.machine.raison


def test_garde_arrete_une_vitesse_ekf_superieure_a_la_consigne():
    """Flux perdu en plein balayage : l'EKF ne se fige pas, sa vitesse s'emballe (SITL, 22/12).
    La position suit donc « assez » la consigne, et aucun ArUco n'est en vue."""
    class Emballee(Simulateur):
        def observation(self):
            o = super().observation()
            if self.machine.etat == m.RECHERCHE and self.t - self.machine.t_etat > 3.0:
                o.vitesse = Vecteur(0.65, 0.0, 0.0)
            return o
    sim = _sim_garde(classe=Emballee, visibles=False)
    _eloignement_max(sim)
    assert sim.machine.raison.startswith("posé sur place (vitesse EKF de 0.65 m/s"), textes(sim)


def test_garde_descend_a_plat_jusqu_au_sol_puis_desarme():
    """Pas de LAND : ArduPilot y garde l'inclinaison en cours, et un EKF aveugle ne freine pas."""
    sim = _sim_garde(**PANNES["EKF fige"])
    _eloignement_max(sim)
    t0 = next(t for t, c in sim.commandes if isinstance(c, m.DescenteAPlat))
    apres = [(t, c) for t, c in sim.commandes if t >= t0 and not isinstance(c, m.Journal)]
    assert {type(c) for _, c in apres} == {m.DescenteAPlat, m.Desarmer}
    assert all(c.lacet == pytest.approx(0.6, abs=0.01) for _, c in apres
               if isinstance(c, m.DescenteAPlat))                  # cap du scénario, tenu
    assert max(b[0] - a[0] for a, b in zip(apres, apres[1:])) < 0.2      # GUID_TIMEOUT : 3 s
    assert sim.t - t0 < 7.0 and sim.pos.z == 0.0 and not sim.arme


def test_garde_passe_en_land_si_la_descente_a_plat_n_a_pas_lieu():
    """Consigne d'assiette ignorée (plugin MAVROS absent) : LAND, plutôt que rester en l'air."""
    class Sourde(Simulateur):
        def appliquer(self, c):
            if not isinstance(c, m.DescenteAPlat):
                super().appliquer(c)
    sim = _sim_garde(classe=Sourde, **PANNES["rotation fausse de 180"])
    _eloignement_max(sim)
    assert (sim.machine.etat, sim.mode) == (m.TERMINEE, "LAND"), textes(sim)


@pytest.mark.parametrize("mode, etat", [("LOITER", m.REPRISE_MANUELLE), ("LAND", m.ATTERRISSAGE)])
def test_garde_rend_la_main_au_pilote_pendant_la_descente_a_plat(mode, etat):
    sim = _sim_garde(**PANNES["EKF fige"])
    while sim.machine.etat != m.ATTERRISSAGE:
        sim.executer(duree=sim.t + 0.05)
    sim.executer(duree=sim.t + 0.5)
    sim.mode, n = mode, len(sim.commandes)
    sim.executer(duree=sim.t + 0.5)
    assert sim.machine.etat == etat
    assert all(isinstance(c, m.Journal) for _, c in sim.commandes[n:])


@pytest.mark.parametrize("mission, methode", [(1, "A"), (1, "B"), (2, "A"), (2, "B"), (3, "A"),
                                              (4, "A"), (4, "B")])
def test_garde_muette_en_vol_sain(mission, methode):
    rng = random.Random(3)
    for graine in range(6):
        aruco = dict(enumerate(aruco_aleatoire(rng, 2)))
        if mission == 2:                 # en vue dès le décollage : vaut avec ou sans recherche
            aruco = {i: (rng.uniform(0.3, 1.4), rng.uniform(-0.4, 0.4)) for i in (0, 1)}
        if mission == 4:
            aruco = {0: (rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3))}
        sim = _sim_garde(mission, aruco, graine=graine, methode=methode)
        sim.executer()
        assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, textes(sim)


def test_garde_muette_pendant_un_balayage_complet():
    """Aller et retour sur la ligne, ArUco absent : le demi-tour ne doit pas la déclencher."""
    sim = _sim_garde(visibles=False).executer()
    assert "non trouvé" in sim.machine.raison, textes(sim)


def test_garde_muette_si_la_vitesse_ekf_manque():
    """Vitesse périmée, donc absente : ce n'est pas une survitesse."""
    class SansVitesse(Simulateur):
        def observation(self):
            o = super().observation()
            if self.machine.etat == m.RECHERCHE:
                o.vitesse = None
            return o
    sim = _sim_garde(classe=SansVitesse).executer()
    assert sim.machine.reussie, textes(sim)


def test_garde_tolere_des_images_aberrantes():
    """Deux fausses détections de suite, à 1 m, ne valent pas un glissement."""
    class Aberrante(Simulateur):
        n = 0

        def vues(self):
            v = super().vues()
            if self.machine.etat == m.APPROCHE and 0 in v:
                self.n += 1
                if self.n % 20 in (0, 1):
                    v[0] = Vecteur(v[0].x, v[0].y + 1.0, v[0].z)
            return v
    sim = _sim_garde(classe=Aberrante)
    sim.executer()
    assert sim.n > 40 and sim.machine.reussie, textes(sim)


def test_garde_inactive_par_defaut_mais_journalisee():
    """Le seuil se choisit d'après les vols : chaque approche donne son glissement et son suivi."""
    assert m.Reglages().glissement_max == 0.0
    sim = _sim_garde(2, {1: (1.2, 0.0), 0: (1.8, 0.3)}, seuil=0.0).executer()
    lignes = [t for t in textes(sim) if "glissement maximal" in t]
    assert [t.split(" :")[0] for t in lignes] == ["ArUco 1", "ArUco 0"]
    assert all("garde inactive" in t for t in lignes)
    assert re.search(r"position EKF suivie à ([7-9]|10)\d % au moins, vitesse EKF 0\.[23]\d m/s "
                     "au plus", lignes[1]), lignes

    sim = _sim_garde(seuil=0.0, **PANNES["EKF fige et rotation fausse de 180 (log 74)"])
    _eloignement_max(sim, duree=20.0)
    assert m.ATTERRISSAGE not in transitions(sim)
    assert sum("position EKF ne suit" in t for t in textes(sim)) == 1          # dit une seule fois
