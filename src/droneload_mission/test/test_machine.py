import pytest

from droneload_mission import machine as m
from droneload_mission.geometrie import Vecteur

from simulateur import Scenario, Simulateur


def reglages(methode):
    return m.Reglages(methode=methode, position_camera=Vecteur(0.10, 0.0, -0.07))


def etats(sim):
    return [t for _, t in sim.journal]


@pytest.mark.parametrize("methode", ["A", "B"])
def test_dix_missions_nominales(methode):
    """Critère de P4-04 : au moins 9 posés sur 10 à 20 cm ou moins, vision bruitée à 3 cm."""
    erreurs = []
    for graine in range(10):
        sim = Simulateur(reglages(methode), Scenario(), graine).executer()
        assert sim.machine.etat == m.TERMINEE, etats(sim)
        erreurs.append(sim.erreur_pose())
    assert sum(e <= 0.20 for e in erreurs) >= 9, erreurs


def test_sequence_b():
    sim = Simulateur(reglages("B"), Scenario(), 1).executer()
    suite = [t.split(" → ")[1].split(" :")[0] for t in etats(sim) if " → " in t]
    assert suite == ["ORIGINE", "GUIDED", "ARMEMENT", "DECOLLAGE", "RECHERCHE", "CENTRAGE",
                     "DESCENTE", "ATTERRISSAGE", "TERMINEE"]


def test_decollage_juste_apres_armement():
    """ArduPilot désarme après 10 s sans décollage : l'ordre part au pas de l'armement."""
    sim = Simulateur(reglages("A"), Scenario(), 0).executer()
    t_arme = next(t for t, c in sim.commandes if isinstance(c, m.Armer))
    t_dec = next(t for t, c in sim.commandes if isinstance(c, m.Decoller))
    assert t_dec - t_arme < 1.0


@pytest.mark.parametrize("methode", ["A", "B"])
def test_cible_jamais_vue(methode):
    r = reglages(methode)
    r.duree_recherche_max = 10.0
    sim = Simulateur(r, Scenario(cible_visible=False), 0).executer()
    assert sim.machine.etat == m.TERMINEE
    assert any("cible non trouvée" in t for t in etats(sim))


@pytest.mark.parametrize("methode", ["A", "B"])
def test_reprise_par_le_pilote(methode):
    sim = Simulateur(reglages(methode), Scenario(mode_pilote_a=4.5), 0).executer()
    assert sim.machine.etat == m.REPRISE_MANUELLE
    t_fin = max(t for t, c in sim.commandes if isinstance(c, m.Journal))
    # Plus aucune consigne après la reprise.
    assert not [c for t, c in sim.commandes if t > t_fin]


def test_perte_de_liaison():
    sim = Simulateur(reglages("B"), Scenario(coupure_liaison_a=4.5), 0).executer(duree=30)
    assert sim.machine.etat == m.PERTE_LIAISON


def test_batterie_faible_atterrit():
    sim = Simulateur(reglages("B"), Scenario(batterie_faible_a=4.5), 0).executer()
    assert sim.machine.etat == m.TERMINEE
    assert any("batterie" in t for t in etats(sim))


def test_cible_perdue_pendant_le_centrage_b():
    """Cible cachée 5 s en plein centrage : arrêt sur place, retour en recherche, puis posé."""
    sim = Simulateur(reglages("B"), Scenario(), 3)
    cachee = {"debut": None}
    original = sim.cible_vue

    def vue():
        if sim.machine.etat == m.CENTRAGE and cachee["debut"] is None:
            cachee["debut"] = sim.t
        if cachee["debut"] is not None and sim.t - cachee["debut"] < 5.0:
            return None
        return original()
    sim.cible_vue = vue
    sim.executer()
    assert sim.machine.etat == m.TERMINEE
    assert any("retour en recherche" in t for t in etats(sim))
    assert sim.erreur_pose() <= 0.20


def test_drone_deja_arme_refuse():
    sim = Simulateur(reglages("A"), Scenario(), 0)
    sim.arme = True
    sim.executer(duree=5)
    assert sim.machine.etat == m.ECHEC
