# Contexte pour Claude Code

Pôle P4 de l'équipe ECE Paris au concours DroneLoad 2027 (Planète Sciences, C'Space). Le pôle P4 couvre la navigation sans GPS, la machine à états de mission (`/mission`), le lancement des nœuds au démarrage et la simulation SITL.

## Matériel

- Châssis Holybro X500 V2, contrôleur de vol Pixhawk 6X sous ArduPilot Copter 4.7.2.
- Ordinateur compagnon Raspberry Pi 5, relié à la Pixhawk en MAVLink 2 par UART.
- Optical flow et télémètre ToF (H-Flow, DroneCAN) fusionnés par l'EKF3 de la Pixhawk.

## Logiciel

- Ubuntu 24.04, ROS 2 Jazzy, MAVROS installé par apt, ArduPilot SITL au tag `Copter-4.7.2`.
- `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` sur toutes les machines.
- Vol commandé en GUIDED par MAVROS : `set_mode`, `cmd/arming`, `cmd/takeoff`, puis consignes de position ou de vitesse.
- Sans GPS, l'origine EKF doit être fixée avant tout ordre GUIDED.
- Navigation sans GPS en SITL : `sim_vehicle.py` sans Gazebo, car avec Gazebo le télémètre simulé renvoie NaN en 4.7.2.

- Avec Gazebo, le SITL vole au GPS simulé : il sert au terrain, aux caméras et à la logique de mission, pas à l'estimation de position.

## État au 13/11/2026

- Le terrain du règlement V0.1 existe en simulation Gazebo (`sitl/gazebo/`, procédure et état des essais dans `sitl/README.md`). Les cotes sont dans `sitl/gazebo/terrain.yaml`, seul fichier à modifier ; le monde est généré.
- `sitl/gazebo/vol_demo.py` est testé en SITL. C'est un vol par points connus d'avance, sans vision ni machine à états. Ce n'est pas la mission.
- Le drone n'a pas volé.

## État au 09/12/2026

- Objectif du rendu PPE : centrage sur l'ArUco 0 et posé, en autonome.
- Deux missions de démonstration (09/12) : 1, posé sur l'ArUco 0 ; 2, largage sur l'ArUco 1 à 1,0 m puis posé sur l'ArUco 0. Décollage à 1,5 m. Placement : mission 1, ArUco 0 entre 1 et 2 m devant le nez ; mission 2, depuis le 15/12, drone posé sur l'ArUco 0 et ArUco 1 collé à côté, sans recherche.
- Paquet `src/droneload_mission` : `/vision`, `/mission`, vision simulée, launch files. Logique testée hors ROS et en SITL sans GPS par `sitl/banc_sitl.py`. **Nœuds ROS jamais lancés.**
- Servo du largueur sur MAIN 5 (SERVO5), décidé le 09/12 : `config/drone/largueur.parm`, PWM à mesurer.
- `config/sitl_sans_gps.parm` existe. `config/drone/precland.parm` est proposé.
- Écart avec `architecture/architecture.md` : elle indique le servo sur SERVO9. La décision du 09/12 (MAIN 5) est plus récente ; l'architecture reste à corriger par l'équipe.
- Le drone vole en LOITER sur flow : stationnaire validé (P2-05), annoncé le 09/12.

## Règles

- Ne rien présenter comme testé ou validé s'il ne l'a pas été. Distinguer : écrit, testé hors ROS, testé en SITL, testé en vol.
- Ne pas inventer de valeur de paramètre, de référence de composant ou de résultat. Demander.
- Le contrat `/vision/cible` est dans `docs/interface-vision-mission.md`. Le modifier avant le code, jamais après.
- Tout changement de paramètre ArduPilot passe par un fichier `.parm` versionné.
- Le dépôt est public : aucun secret, aucun identifiant Wi-Fi.
- Rédaction en français, phrases courtes, chaque choix technique suivi de sa raison.
- En cas de contradiction entre ce fichier, `architecture/architecture.md` et `docs/interface-vision-mission.md`, ne pas trancher seul : signaler l'écart et demander.

## Sur le Pi 5 du drone (session Claude Code par SSH)

Cette section vaut quand Claude Code tourne sur le Pi 5 monté sur le drone. Tom écrit en français, de façon concise : répondre de même, court, sans reformuler sa question.

### Sécurité, sans exception

- Hélices retirées par défaut. Les considérer comme retirées seulement si Tom l'a dit dans la session ; sinon, demander avant toute commande qui touche aux moteurs, au mode ou à la pince.
- Ne jamais armer (`/mavros/cmd/arming`, RC, `MAV_CMD_COMPONENT_ARM_DISARM`), ni appeler `/mission/demarrer`, ni décoller, ni changer de mode de vol sans une demande explicite de Tom dans la session en cours. Une demande vaut pour une fois.
- Ne jamais modifier un paramètre de la Pixhawk (Mission Planner, `mavros/param`, `param set`, `.parm` chargé) ni `src/droneload_mission/config/mission.yaml` sans l'accord de Tom. Proposer la modification et sa raison, puis attendre.
- Ne pas commander la pince (`MAV_CMD_DO_GRIPPER`, commande 211) sans demande de Tom : elle lâche la charge.
- Ne rien inventer sur le matériel : référence, câblage, valeur, résultat. Écrire « non vérifié » pour ce qui ne l'a pas été, et demander.
- Pas de `apt upgrade`, ni de `pip install` hors venv, sans accord. Raison : un numpy mis à jour par pip casse `cv_bridge` d'apt.
- Ne pas pousser sur `main`. Une PR demande l'accord de Tom. Aucun mot de passe, clé ni réseau Wi-Fi dans le dépôt (public).

### Matériel (état au 10/12/2026)

- Pixhawk 6X, ArduCopter 4.7.2. Lien Pi ⇄ TELEM2, `/dev/ttyAMA0` à 921600 bauds (`SERIAL2_BAUD 921`), port vérifié par Tom le 10/12.
- Caméra Camera Module 3 Wide (IMX708), à l'avant, pointée vers le sol, objectif à 0,13 m devant le centre. y et z de `position_camera` non mesurés.
- Radio ELRS (récepteur sur le port GPS2 de la Pixhawk). Voie 5 = inter SA = armer/désarmer (`RC5_OPTION 153`). Voie 6 = modes ALT_HOLD / LOITER / LAND. Voie 8 = pince (`RC8_OPTION 19`).
- Largueur : servo sur MAIN 5 (`SERVO5_FUNCTION 28`), monté. Pince : `GRIP_GRAB` 2000, `GRIP_RELEASE` 1000, `GRIP_NEUTRAL` 1500 dans la config du drone (Tom, 11/12). `config/drone/largueur.parm` (1900/1100) est périmé.
- Moteurs T-Motor AIR2213, ESC AIR 20 A, masse à pleine charge 2,035 kg avec batterie et protections d’hélice (pesée du 11/12). `architecture/architecture.md` indique encore T2814 et SERVO9 : il est en retard, les valeurs ci-dessus priment.
- Config de référence de la Pixhawk : `config/drone/config_auto_ok_largueur_ok.param` (lecture seule).

### Logiciel, vérifié ou non

- MAVROS 2.16 sur le Pi, installation complète (Tom, 10/12).
- Calibration de la caméra : `~/calib_imx708/calibration_imx708_2026-12-09.yaml` (faite le 09/12, même caméra). Vérifier sa présence par `ls` avant de lancer.
- `rotation_image_deg: 90.0` dans `mission.yaml` : contrôle au sol de Tom le 11/12 sur deux axes. La valeur −90 du 10/12 inversait les deux axes. Refaire le contrôle n° 2 de `src/droneload_mission/README.md` après chaque démontage de la caméra : une erreur de signe éloigne le drone de la cible. Un `-p` en ligne de commande ne change pas le fichier chargé en vol : vérifier par `ros2 param get /vision rotation_image_deg`.
- `/vision` sur le Pi (11/12) : OpenCV 4.6 d'apt, Picamera2 seulement dans `~/venv_vision`. Pour que `/vision` démarre, launch compris, après les `source` : `export PYTHONPATH=$PYTHONPATH:/usr/lib/python3/dist-packages:/usr/local/lib/python3/dist-packages:$HOME/venv_vision/lib/python3.12/site-packages`. Raison de l'ordre : le numpy d'apt doit passer avant celui du venv. Mesuré le 11/12 : 15 images/s, détection 32 ms (médiane), exposition 9 993 µs.
- Premier vol GUIDED commandé par le Pi le 11/12 (log 74) : dérive vers l'arrière droite, causée par la rotation −90. La position EKF restait figée pendant la dérive (flux ≈ 0) : non réglé dans la PR 8.
- Avant le premier vol commandé par le Pi : liste « À mesurer ou vérifier » de `src/droneload_mission/README.md`.

### Build

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd ~/droneload-p4-navigation
touch venv_vision/COLCON_IGNORE   # une fois, si venv_vision est dans le dépôt : colcon ne doit pas le parcourir
colcon build --symlink-install --packages-select droneload_mission
source install/setup.bash
```

Ne pas activer `venv_vision` dans le terminal qui lance ROS 2 (même raison que le venv ArduPilot).

### Lancement des missions (sur demande de Tom seulement)

```bash
# Mission 1 : posé sur l'ArUco 0
ros2 launch droneload_mission drone.launch.py mission:=1 \
  fichier_calibration:=$HOME/calib_imx708/calibration_imx708_2026-12-09.yaml
# Mission 2 : largage sur l'ArUco 1 à 1,0 m, puis posé sur l'ArUco 0
ros2 launch droneload_mission drone.launch.py mission:=2 \
  fichier_calibration:=$HOME/calib_imx708/calibration_imx708_2026-12-09.yaml
# Mission 3 : décollage à 1,5 m, stationnaire 5 s, posé sur place (sans vision)
ros2 launch droneload_mission drone.launch.py mission:=3 \
  fichier_calibration:=$HOME/calib_imx708/calibration_imx708_2026-12-09.yaml
# Mission 4 : drone posé sur l'ArUco 0, décollage, centrage 5 s, posé sur l'ArUco 0 (sans recherche)
ros2 launch droneload_mission drone.launch.py mission:=4 \
  fichier_calibration:=$HOME/calib_imx708/calibration_imx708_2026-12-09.yaml
```

- `fichier_calibration` est obligatoire : sans lui, `/vision` refuse de démarrer.
- Options : `gcs_url:=udp://@IP_DU_PC:14550` (Mission Planner), `methode_pose:=B` (repli sans precision landing).
- Le lancement ne fait pas décoller : la mission attend `ros2 service call /mission/demarrer std_srvs/srv/Trigger`. Cet appel fait décoller le drone : jamais sans demande explicite de Tom.
- Suivi : `/mission/etat`, `/vision/etat`. Posé sur place : `ros2 service call /mission/atterrir std_srvs/srv/Trigger`.
- Contrôle de `/vision` seule, au sol : commande du contrôle n° 2 de `src/droneload_mission/README.md`.
- Tests hors ROS : `cd src/droneload_mission && python3 -m pytest -q test/`.

## Architecture complète du drone

@architecture/architecture.md
