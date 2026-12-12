# Paramètres ArduPilot

- `sitl_sans_gps.parm` : simulation sans GPS (flow et télémètre simulés).
- `drone/` : paramètres du drone réel, exportés depuis Mission Planner après chaque séance de réglage.

Un changement de paramètre sur le drone passe par un commit.
- `drone/config_auto_ok_largueur_ok.param` : configuration complète de la Pixhawk du drone, exportée de Mission Planner par Tom (versée le 10/12/2026). C'est la configuration à jour d'après Tom. Elle fait foi face aux deux fichiers proposés ci-dessous (exemple : GRIP_GRAB 2000, GRIP_RELEASE 1000, GRIP_NEUTRAL 1500). Attention : GRIP_NEUTRAL diffère de GRIP_GRAB, la pince part au neutre à la mise sous tension.
- `drone/precland.parm` : Precision Landing par LANDING_TARGET (méthode A de `droneload_mission`). Proposé, testé en SITL seulement.
- `drone/largueur.parm` : servo du largueur sur MAIN 5 (Gripper). Proposé, PWM à mesurer, testé en SITL seulement.
- `drone/vol_interieur_guided.parm` : cap sans boussole (`EK3_SRC1_YAW 0`), flux TELEM2 à 20 Hz (`MAV2_*`) et `PLND_STRICT 0` pour le vol GUIDED intérieur (suite aux logs 74 et 79). Proposé, non testé en vol.
