# Campagne SITL du 09/12/2026 après-midi : missions 1 et 2

## Conditions

- ArduCopter SITL, tag `Copter-4.7.2`, quadri `+`, sans GPS : `config/sitl_sans_gps.parm` (flow et télémètre simulés, precision landing par LANDING_TARGET, pince simulée sur SERVO5).
- Machine à états de `droneload_mission`, pilotée par `sitl/banc_sitl.py` (pymavlink, **sans ROS ni MAVROS**).
- Vision simulée sur la vérité du simulateur : bruit 3 cm, latence 0,1 s, champ rectangulaire 102° × 67°, caméra 10 cm devant le centre.
- Décollage à 1,5 m, largage à 1,0 m. ArUco posés entre 1 et 2 m devant le nez, jusqu'à 0,5 m sur le côté.
- Erreurs mesurées : distances vraies (SIMSTATE) entre le drone et l'ArUco au largage et au posé.
- Largage vérifié par l'accusé de MAV_CMD_DO_GRIPPER et par la sortie SERVO5 0,5 s après l'ordre.
- Simulation accélérée ×3. Le simulateur n'a ni le poids, ni l'inertie, ni le flow réels du drone.

## Mission 1 : posé sur l'ArUco 0, 10 placements

| Réussies | Erreur de posé médiane | Erreur de posé max |
|---|---|---|
| 10/10 | 1,6 cm | 3,2 cm |

## Mission 2 : largage sur l'ArUco 1 puis posé sur l'ArUco 0, 10 placements

| Réussies | Largage : erreur médiane / max | Hauteur de largage | Posé : erreur médiane / max | Pince |
|---|---|---|---|---|
| 10/10 | 2,5 cm / 4,2 cm | 1,00 à 1,03 m | 1,0 cm / 2,4 cm | serrage et largage acceptés, SERVO5 à 1100 µs (GRIP_RELEASE) après le largage |

Placements testés : ArUco 1 avant ou après l'ArUco 0 sur l'axe, de part et d'autre, à 1,0 m (vu dès le décollage) et à 2,0 m (vu seulement en avançant).

## Cas dégradés (mission 2 sauf mention)

| Cas | Résultat |
|---|---|
| ArUco hors de la zone, mission 1 | balayage jusqu'à 2,5 m, retour au départ, posé sur place, mission non réussie |
| ArUco hors de la zone | idem, **aucun largage** (pince seulement serrée) |
| 30 % d'images sans détection | réussie, largage 2,5 cm, posé 2,6 cm |
| Bruit 6 cm, latence 0,2 s | réussie, largage 4,6 cm, posé 3,6 cm |
| Pilote en LOITER 10 s après l'armement | `REPRISE_MANUELLE`, plus aucune consigne ni largage |
| Posé en méthode B | réussie, largage 2,5 cm, posé 3,0 cm |

## Ce que la campagne ne prouve pas

- La couche ROS 2 et MAVROS : jamais lancée (topics, QoS, plugin `landing_target`, service `cmd/command`).
- La vision réelle : détection au bord de l'image grand angle, latence, distorsion.
- Le largueur réel : PWM, temps d'ouverture, chute de la charge depuis 1 m.
- Le vol réel : flow sur le vrai sol, effet de sol, souffle des hélices sur la charge.
