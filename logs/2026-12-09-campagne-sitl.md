# Campagne SITL du 09/12/2026 : centrage et posé sur l'ArUco

## Conditions

- ArduCopter SITL, tag `Copter-4.7.2`, quadri `+`, sans GPS : `config/sitl_sans_gps.parm` (flow et télémètre simulés, EKF3 sur le flow, Precision Landing par LANDING_TARGET).
- Machine à états de `droneload_mission`, pilotée par `sitl/banc_sitl.py` (pymavlink, **sans ROS ni MAVROS**).
- Vision simulée sur la vérité du simulateur : bruit gaussien 3 cm, latence 0,1 s, champ de 40°, caméra à 10 cm devant le centre. Méthode A : LANDING_TARGET en BODY_FRD, position valide, comme le plugin `landing_target` de MAVROS.
- Cible à 0,2 à 0,7 m du point de décollage. Hauteur de recherche 1,2 m.
- Erreur mesurée : distance vraie entre le point de posé et la cible (SIMSTATE), pas l'estimation de l'EKF.
- Simulation accélérée ×3. Le simulateur n'a ni le poids, ni l'inertie, ni le flow réels du drone.

## Missions nominales, 10 par méthode

| Méthode | Posés | Erreur médiane | Erreur max | Critère P4-04 (≥ 9/10 à ≤ 20 cm) |
|---|---|---|---|---|
| A, Precision Landing | 10/10 | 1,4 cm | 3,2 cm | atteint en SITL |
| B, centrage en GUIDED | 10/10 | 2,4 cm | 4,0 cm | atteint en SITL |

## Cas dégradés

| Cas | A | B |
|---|---|---|
| 30 % d'images sans détection | posé, 0,2 cm | posé, 2,0 cm |
| Cible hors du champ (6 m) | recherche 30 s, puis atterrissage sur place | idem |
| Pilote passe en LOITER 8 s après l'armement | `REPRISE_MANUELLE`, plus aucune consigne | idem |
| Bruit 6 cm, latence 0,2 s | posé, 2,0 cm | posé, 2,1 cm |

## Ce que la campagne ne prouve pas

- La couche ROS 2 et MAVROS : jamais lancée.
- La vision réelle : détection, latence et distorsion sur le Pi.
- Le comportement en vol : flow sur le vrai sol, vent des hélices, effet de sol sous 0,5 m.

## Observations

- Sans GPS, l'armement est refusé environ 18 s après le démarrage du SITL (« Accels inconsistent », puis « Gyros inconsistent ») : la machine répète la demande toutes les 2 s et arme dès que la Pixhawk accepte.
- Méthode A : ArduPilot affiche « PrecLand: Target Found » avant le passage en LAND, puis « Target Lost » au posé, quand la caméra est trop près du sol. Normal.
