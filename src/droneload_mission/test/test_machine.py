import math
import random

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
    # Precision landing seulement sur l'ArUco 0 : jamais l'ArUco 1 relayé à la Pixhawk.
    suivis = [c.ident for _, c in sim.commandes if isinstance(c, m.SuivreCible)]
    assert suivis == [None, 0]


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
