# droneload_mission

Deux missions de démonstration, sans pilote, ArUco du dictionnaire `DICT_4X4_50` posés au sol entre 1 et 2 m devant le nez du drone.

| Mission | Déroulé |
|---|---|
| 1 | Décollage à 1,5 m, recherche de l'ArUco 0, approche, precision landing dessus |
| 2 | Décollage à 1,5 m, recherche de l'ArUco 1, descente à 1,0 m, largage, remontée à 1,5 m, puis recherche de l'ArUco 0 et precision landing dessus |

On choisit la mission au lancement : `mission:=1` ou `mission:=2`.

## Niveau de preuve au 09/12/2026

| Élément | Niveau |
|---|---|
| Géométrie (pixel → mètres, correction d'attitude, LANDING_TARGET, champ de la caméra) | testé hors ROS |
| Détection ArUco sur images synthétiques, au cm près | testé hors ROS |
| Machine à états des deux missions, cas dégradés | testé hors ROS, puis testé en SITL par `sitl/banc_sitl.py` (pymavlink, sans ROS) |
| Largage par MAV_CMD_DO_GRIPPER sur SERVO5 | testé en SITL (pince simulée) |
| Nœuds `/vision`, `/mission`, `/vision` simulée, launch files | **écrits, jamais lancés sous ROS 2** |
| Tout le reste | jamais testé en vol |

Le banc SITL fait tourner la même machine à états que le nœud `/mission`, contre le vrai code d'ArduPilot 4.7.2. Il ne teste pas la couche MAVROS : noms de topics, QoS, plugin `landing_target`, service `cmd/command`. C'est le premier essai à faire avec ROS. Résultats : `logs/2026-12-09-campagne-sitl-missions.md`.

## Comment le drone trouve les ArUco

À 1,5 m, la caméra voit environ ±1,8 m sur les côtés mais seulement ±1,0 m devant et derrière. Un ArUco à 2 m devant n'est donc pas vu au décollage.

- **Recherche.** Le drone avance à 0,3 m/s sur la ligne de son cap de décollage, jusqu'à 2,5 m. S'il n'a rien vu, il revient au point de décollage et s'y pose.
- **Mémoire.** Chaque ArUco vu est mémorisé en position locale. En mission 2, l'ArUco 0 est souvent vu pendant l'approche de l'ArUco 1 : après le largage, le drone y va directement.
- **Approche.** Centrage en GUIDED par consignes de vitesse, à 1,5 m, jusqu'à moins de 20 cm.

Conséquence pratique : **poser le drone le nez vers les ArUco**.

## Largage (mission 2)

1. Avant l'armement, la mission serre la pince (MAV_CMD_DO_GRIPPER, serrer). Raison : ArduPilot met la pince au neutre au démarrage, pas en position serrée.
2. Au-dessus de l'ArUco 1, descente à 1,0 m sans perdre le centrage.
3. Largage quand l'écart reste sous 10 cm, la vitesse sous 0,15 m/s et la hauteur à 1,0 m ± 15 cm pendant 1 s.
4. Stationnaire de 1,5 s, puis remontée à 1,5 m.

Le servo est sur **MAIN 5** : `config/drone/largueur.parm` (SERVO5_FUNCTION = 28). Les PWM de serrage et de largage sont à mesurer sur le mécanisme.

## Posé

**Méthode A, precision landing (par défaut).** Une fois au-dessus de l'ArUco 0, la mission passe en LAND. `/mission` relaie à la Pixhawk les mesures de l'ArUco 0 seulement, en LANDING_TARGET. ArduPilot centre et pose.
- Raisons : ArduPilot corrige l'attitude et la latence (`PLND_LAG`), filtre le bruit et gère la cible perdue. Aucun gain à régler côté Pi.
- Prérequis : `config/drone/precland.parm`, plugin `landing_target` de MAVROS (`mavros_extras`) avec `listen_lt: true` (fait par `config/mavros.yaml`).

**Méthode B, descente en GUIDED (repli).** `methode_pose:=B`. Descente centrée, puis LAND sous 0,40 m. Sert si A ne marche pas sur le drone.

## Surveillances, dans tous les états de vol

- **Mode changé par le pilote** : `REPRISE_MANUELLE`, la mission n'envoie plus rien. C'est la reprise par l'inter de mode.
- **Plus d'état MAVROS pendant 2 s** : `PERTE_LIAISON`. ArduPilot arrête les consignes de vitesse au bout de 3 s ; le pilote reprend.
- **Désarmé en vol** : `ECHEC`.
- **Batterie sous 3,5 V par élément**, **mission de plus de 240 s** ou **ArUco non trouvé** : atterrissage sur place, sans larguer.
- **ArUco perdu plus de 3 s** pendant l'approche ou la descente : retour en recherche (position mémorisée).

## Sur le Pi 5

```bash
sudo apt install ros-jazzy-mavros ros-jazzy-mavros-extras ros-jazzy-cv-bridge \
                 ros-jazzy-geographic-msgs python3-opencv
cd ~/droneload-p4-navigation
colcon build --symlink-install --packages-select droneload_mission
source install/setup.bash
ros2 launch droneload_mission drone.launch.py mission:=1      # ou mission:=2
# dans un autre terminal, drone posé nez vers les ArUco, pilote prêt :
ros2 service call /mission/demarrer std_srvs/srv/Trigger
```

Argument obligatoire avec la caméra du Pi : `fichier_calibration:=/chemin/calibration_imx708_2026-12-09.yaml`. Sans lui, `/vision` refuse de démarrer. Raison : sans calibration, l'écart est faux d'environ 8 cm à 1,5 m, sans que rien ne le signale.

Arguments utiles : `methode_pose:=B`, `gcs_url:=udp://@IP_DU_PC:14550` (Mission Planner en Wi-Fi), `source:=v4l2`.

Pannes de la vision (contrat v4, `docs/interface-vision-mission.md`) : si la caméra ne s'ouvre pas ou cesse de répondre, `/vision` publie « ERREUR caméra : … » sur `/vision/etat`, puis s'arrête. Le reste du lancement continue : en vol, couper aussi `/mission` et MAVROS serait plus dangereux.

Suivi pendant le vol : `/mission/etat` et `/vision/etat`. Atterrissage sur place demandé par l'opérateur : `ros2 service call /mission/atterrir std_srvs/srv/Trigger`.

**Picamera2 sous Ubuntu 24.04 : à vérifier.** Picamera2 et la version de libcamera pour le Pi 5 sont fournies par Raspberry Pi OS, pas par Ubuntu. Sous Ubuntu 24.04, il faut compiler la libcamera de Raspberry Pi (`github.com/raspberrypi/libcamera`, pipelines `rpi/vc4,rpi/pisp`, option `-Dpycamera=enabled`) et libpisp, puis installer Picamera2 sans laisser pip mettre numpy à jour. Raison : `cv_bridge` d'apt est compilé pour le numpy 1.26 d'Ubuntu. Contrôle : `cam -l` liste l'imx708, et la liste des modes de Picamera2 contient 2304 × 1296.

## Calibration de la caméra (P3-04)

Programme `calibrer_camera`, sans ROS, à lancer sur le Pi avec la caméra montée sur le drone. Damier par défaut : 9 × 6 coins intérieurs, cases de 34 mm (`--colonnes`, `--lignes`, `--cote` sinon).

```bash
ros2 run droneload_mission calibrer_camera capturer --dossier ~/calib_imx708     # ou python3 -m droneload_mission.calibration_camera
ros2 run droneload_mission calibrer_camera calibrer --dossier ~/calib_imx708
ros2 run droneload_mission calibrer_camera verifier --calibration ~/calib_imx708/calibration.yaml --aruco 0.20
ros2 launch droneload_mission drone.launch.py fichier_calibration:=$HOME/calib_imx708/calibration.yaml
```

- **Capture.** Même résolution (1536 × 864), même mode capteur (2304 × 1296, plein champ) et même mise au point fixe (`position_lentille`) que `/vision`. Une image est prise quand le damier reste immobile dans une position nouvelle. Viser 40 vues, damier entre 0,6 et 1,5 m, dans les quatre coins et les bords de l'image, incliné jusqu'à 40°. Le damier doit être plat (collé sur un carton rigide).
- **Calcul.** Trois modèles : `plumb_bob` (standard, 5 coefficients), `rational_polynomial` (8) et `equidistant` (fisheye). Le choix se fait sur l'erreur de reprojection de vues exclues du calcul (validation croisée), pas sur l'erreur d'apprentissage, qui favorise toujours le modèle le plus riche. Le plus simple l'emporte à 5 % près. Cible : moins de 0,5 px.
- **Sortie.** `calibration.yaml` au format camera_info, plus une image de contrôle (les lignes du damier redressé doivent être droites).
- **Vérification.** `verifier` donne la distance caméra → damier ou ArUco, à comparer au mètre ruban.
- Changer `largeur`, `taille_capteur` ou `position_lentille` impose de recalibrer. `/vision` refuse de démarrer si le mode capteur ou la position de lentille diffèrent de ceux de la calibration.

## En SITL

ArduPilot à part, comme dans `sitl/README.md` (SITL sans Gazebo, `config/sitl_sans_gps.parm`), puis :

```bash
ros2 launch droneload_mission sitl.launch.py mission:=1
ros2 launch droneload_mission sitl.launch.py mission:=2 cibles:="[1, 1.2, -0.3, 0, 1.8, 0.4]"
ros2 service call /mission/demarrer std_srvs/srv/Trigger
```

Sans ROS : `python3 sitl/banc_sitl.py src/droneload_mission --mission 2`.

## Tests hors ROS

```bash
cd src/droneload_mission && python3 -m pytest -q test/
```

## À mesurer ou vérifier avant le premier vol commandé par le Pi

1. `position_camera` sur le drone (centre du châssis → centre de l'objectif). x = 0,13 m mesuré le 10/12 ; y et z restent à mesurer.
2. `rotation_image_deg`, sur deux axes. Raison : une image tournée de 90° ou en miroir passe un test sur le seul axe avant. Drone désarmé, hélices retirées, tenu à plat, objectif à environ 1,2 m du sol. Lancer `/vision` seul, avec la calibration (sinon il refuse de démarrer) : `ros2 run droneload_mission vision --ros-args -p fichier_calibration:=$HOME/calib_imx708/calibration_imx708_2026-12-09.yaml -p taille_marqueur:=0.228`. Lancé ainsi, sa `position_camera` reste à zéro : les écarts partent de l'objectif. Sans MAVROS, la hauteur vient de la taille de l'ArUco, d'où `taille_marqueur` = 0,228 pour l'ArUco de test. ArUco 0 à 30 cm devant et 20 cm à gauche de l'objectif : `/vision/etat` doit afficher avant ≈ +30 cm, gauche ≈ +20 cm. Lecture inverse sur les deux axes : 180°. Avant ≈ −20, gauche ≈ +30 : 90°. Avant ≈ +20, gauche ≈ −30 : −90°. Un seul axe inversé : image en miroir, que l'angle ne corrige pas. Contre-essai avec l'ArUco devant à droite. Valeur retenue le 11/12 : +90° (haut de l'image vers la droite du drone), écrite dans `config/mission.yaml`. La valeur −90 du 10/12 inversait les deux axes (vol GUIDED du log 74). Attention : un `-p rotation_image_deg:=…` sur la ligne de commande ne modifie pas `mission.yaml`, que le launch charge en vol. Après le contrôle, vérifier la valeur réellement chargée par le launch de vol : `ros2 param get /vision rotation_image_deg`. Après toute modification de `mission.yaml`, refaire `colcon build` (sans `--symlink-install`, le launch lit la copie de `install/`).
3. Calibration au damier (`calibrer_camera`, section plus haut), passée en `fichier_calibration`. Sans elle, `/vision` refuse de démarrer avec la caméra du Pi.
4. Exposition : la ligne de statistiques de `/vision` (toutes les 5 s) doit afficher environ 10 000 µs. Sinon, la libcamera ignore la consigne `exposition_us`.
5. Le topic du télémètre : `ros2 topic list | grep distance_sensor`. Sans lui, la vision prend la hauteur par la taille de l'ArUco (`taille_marqueur` = vraie taille imprimée).
6. `/mavros/landing_target/raw` existe (méthode A).
7. `PLND_LAG` : la latence de la vision, lue dans les logs de `/vision` (médiane de détection, toutes les 5 s).
8. Largueur : `GRIP_GRAB` et `GRIP_RELEASE` mesurés, `GRIP_NEUTRAL` = `GRIP_GRAB`, puis test au sol hélices retirées : `ros2 service call /mavros/cmd/command mavros_msgs/srv/CommandLong "{command: 211, param1: 1, param2: 0}"` doit ouvrir la pince.
9. Place libre : 2,5 m devant le drone, au moins 1 m sur les côtés, 2 m sous plafond.
