"""Fusion des paramètres YAML et des arguments de lancement ROS 2.

Sous ROS 2 Jazzy, `launch_ros` écrit un dictionnaire de paramètres en ligne sous la clé `/**`
dans un fichier temporaire passé après `mission.yaml`. Quand `mission.yaml` contient des blocs
nommés (`/vision`, `/mission`), ceux-ci sont plus spécifiques que `/**` et écrasent les arguments
passés au `ros2 launch` (ex. `mission:=4`, `fichier_calibration:=...`).

Fusionner `/**`, `/{nom_noeud}` et `{nom_noeud}`, puis appliquer les surcharges dans un seul
dictionnaire garantit que les arguments de la ligne de commande priment toujours.
"""

import dataclasses

import yaml

from . import machine as m
from .geometrie import Vecteur


def charger_parametres(chemin_yaml, nom_noeud, surcharges=None):
    """Charge `chemin_yaml` pour `nom_noeud` et applique `surcharges` par-dessus."""
    with open(chemin_yaml, encoding="utf-8") as f:
        donnees = yaml.safe_load(f) or {}
    parametres = {}
    for cle in ("/**", f"/{nom_noeud}", nom_noeud):
        bloc = (donnees.get(cle) or {}).get("ros__parameters")
        if isinstance(bloc, dict):
            parametres.update(bloc)
    if surcharges:
        parametres.update(surcharges)
    return parametres


def reglages_depuis_dict(donnees):
    """Construit `machine.Reglages` depuis un dictionnaire de paramètres (ex. `mission.yaml`)."""
    valeurs = {}
    for f in dataclasses.fields(m.Reglages):
        if f.name not in donnees:
            continue
        if f.name == "position_camera":
            valeurs[f.name] = Vecteur(*[float(v) for v in donnees[f.name]])
        else:
            valeurs[f.name] = float(donnees[f.name])
    return m.Reglages(**valeurs)

