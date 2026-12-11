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
    rng = random.Random(2)
    for graine in range(10):
        a1, a0 = aruco_aleatoire(rng, 2)
        sim = Simulateur(reglages(), m.plan_mission(2, methode),
                         Scenario(aruco={1: a1, 0: a0}), graine).executer()
        assert sim.machine.etat == m.TERMINEE and sim.machine.reussie, (a1, a0, textes(sim))
        assert len(sim.largages) == 1
        x, y, z = sim.largages[0]
        assert sim.erreur(1, (x, y)) <= 0.10, (a1, a0, sim.erreur(1, (x, y)))
        assert abs(z - 1.0) <= 0.15
        assert sim.erreur(0) <= 0.20, (a1, a0, sim.erreur(0))


def test_mission2_sequence_et_pince():
    sim = Simulateur(reglages(), m.plan_mission(2),
                     Scenario(aruco={1: (1.3, -0.3), 0: (1.9, 0.4)}), 0).executer()
    assert transitions(sim) == [
        "ORIGINE", "GUIDED", "SAISIE", "ARMEMENT", "DECOLLAGE",
        "RECHERCHE", "APPROCHE", "DESCENTE_LARGAGE", "LARGAGE", "REMONTEE",
        "RECHERCHE", "APPROCHE", "PRECISION_LANDING", "TERMINEE"]
    pinces = [(t, c.lacher) for t, c in sim.commandes if isinstance(c, m.Pince)]
    t_arme = next(t for t, c in sim.commandes if isinstance(c, m.Armer))
    assert pinces[0][1] is False and pinces[0][0] < t_arme      # serrée avant l'armement
    assert [lacher for _, lacher in pinces] == [False, True]    # un seul largage
    # Precision landing seulement sur l'ArUco 0 : jamais l'ArUco 1 relayé à la Pixhawk.
    suivis = [c.ident for _, c in sim.commandes if isinstance(c, m.SuivreCible)]
    assert suivis == [None, 0]


def test_mission2_aruco0_retrouve_par_la_memoire():
    """L'ArUco 0, vu pendant l'approche de l'ArUco 1, hors du champ après la remontée."""
    sim = Simulateur(reglages(), m.plan_mission(2),
                     Scenario(aruco={1: (2.0, 0.0), 0: (1.0, 0.0)}), 4).executer()
    assert sim.machine.reussie and sim.erreur(0) <= 0.20
    assert 0 in sim.machine.memoire


# ----------------------------------------------------------- cas dégradés

@pytest.mark.parametrize("mission", [1, 2])
def test_aruco_jamais_vu_balayage_puis_pose(mission):
    sim = Simulateur(reglages(), m.plan_mission(mission), Scenario(visibles=False), 0).executer()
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
    sim = Simulateur(reglages(), m.plan_mission(mission), Scenario(mode_pilote_a=8.0), 0).executer()
    assert sim.machine.etat == m.REPRISE_MANUELLE
    t_fin = max(t for t, c in sim.commandes if isinstance(c, m.Journal))
    assert not [c for t, c in sim.commandes if t > t_fin]


def test_perte_de_liaison():
    sim = Simulateur(reglages(), m.plan_mission(2), Scenario(coupure_liaison_a=8.0), 0)
    sim.executer(duree=40)
    assert sim.machine.etat == m.PERTE_LIAISON


def test_batterie_faible_atterrit_sans_larguer():
    sim = Simulateur(reglages(), m.plan_mission(2), Scenario(batterie_faible_a=6.0), 0).executer()
    assert sim.machine.etat == m.TERMINEE and not sim.machine.reussie
    assert "batterie" in sim.machine.raison


def test_aruco1_cache_pendant_la_descente():
    """ArUco 1 caché 5 s pendant la descente vers 1 m : retour en recherche, puis largage."""
    sim = Simulateur(reglages(), m.plan_mission(2),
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


def test_missions_1_et_2_inchangees():
    assert m.plan_mission(1) == [m.Poser(0, "A")]
    assert m.plan_mission(2, "B") == [m.Larguer(1), m.Poser(0, "B")]
