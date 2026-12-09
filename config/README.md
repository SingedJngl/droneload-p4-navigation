# Paramètres ArduPilot

- `sitl_sans_gps.parm` : simulation sans GPS (flow et télémètre simulés).
- `drone/` : paramètres du drone réel, exportés depuis Mission Planner après chaque séance de réglage.

Un changement de paramètre sur le drone passe par un commit.
- `drone/precland.parm` : Precision Landing par LANDING_TARGET (méthode A de `droneload_mission`). Proposé, testé en SITL seulement.
- `drone/largueur.parm` : servo du largueur sur MAIN 5 (Gripper). Proposé, PWM à mesurer, testé en SITL seulement.
