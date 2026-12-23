# droneload_mission

Quatre missions de démonstration, sans pilote, avec des ArUco du dictionnaire `DICT_4X4_50` posés au sol. Le placement du drone dépend de la mission.

| Mission | Déroulé |
|---|---|
| 1 | ArUco 0 entre 1 et 2 m devant le nez. Décollage à 1,5 m, recherche de l'ArUco 0, approche, precision landing dessus |
| 2 | Drone posé sur l'ArUco 0, ArUco 1 collé à côté. Décollage à 1,5 m, largage sur l'ArUco 1 à 1,0 m, remontée à 1,5 m, puis precision landing sur l'ArUco 0. Sans recherche |
| 3 | Décollage à 1,5 m, stationnaire de 5 s au-dessus du point de décollage, LAND sur place. Sans vision ni ArUco |
| 4 | Drone posé sur l'ArUco 0. Décollage à 1,5 m, centrage sur l'ArUco 0 tenu 5 s, puis posé dessus. Sans recherche |

On choisit la mission au lancement : `mission:=1`, `2`, `3` ou `4`. **La mission 2 a changé le 15/12 : le drone part posé sur l'ArUco 0**, il ne cherche plus les ArUco devant lui.

## Missions 3 et 4 : essais découpés (proposé le 11/12, non essayé en vol)

Raison : après les échecs en vol des missions complètes, on sépare les difficultés. La mission 3 teste seulement la chaîne GUIDED (origine EKF, mode, armement, décollage, tenue de position, LAND). La mission 4 ajoute le centrage sur un ArUco et le posé dessus, sans la recherche ni la translation vers une autre cible.

**Mission 3.** Mêmes états de préparation que la mission 1 (`ORIGINE → GUIDED → ARMEMENT → DECOLLAGE`). Puis `STATIONNAIRE` : consignes de vitesse vers le point de décollage, à la hauteur de vol, pendant `duree_stationnaire` (5 s). Puis LAND (`ATTERRISSAGE`). Aucune consigne de cible, aucune commande de pince.
- La correction vers le point de décollage se fie à la position EKF. Si le flow ne voit rien (position figée, comme au vol du log 74), le drone peut dériver sans que la mission le voie. C'est justement ce que cet essai doit montrer : surveiller la dérive réelle et reprendre la main si besoin.
- `/vision` n'est pas utilisée. Si elle refuse de démarrer, la mission 3 marche quand même.

**Mission 4.** Poser le drone **sur** l'ArUco 0, centré. Après le décollage, la mission passe directement en `APPROCHE` (pas de `RECHERCHE`). Elle centre le drone sur l'ArUco 0 à 1,5 m et attend que l'écart reste sous 20 cm et la vitesse sous 0,2 m/s pendant `duree_stationnaire` (5 s). Puis posé : precision landing (méthode A) ou descente en GUIDED (`methode_pose:=B`).
- ArUco pas vu 3 s après le décollage, perdu plus de 3 s, ou centrage non tenu en `delai_centrage` (30 s) : LAND sur place. Raison : sans recherche, le drone ne doit pas partir en translation.
- Méthode A : si la cible est perdue en LAND, c'est la Pixhawk qui décide, selon `PLND_STRICT`. Avec `PLND_STRICT 1` (config du drone), elle remonte pour chercher la cible si elle est encore au-dessus de 0,75 m 4 s après la dernière détection. Depuis 1,5 m, cela n'est pas arrivé en SITL (22/12). `methode_pose:=B` évite ce comportement : la mission garde la main jusqu'à 0,40 m.

**Pause de 7 s en LAND, normale.** Avec `PLND_ENABLED 1` et `PLND_STRICT 1` (config du drone), ArduPilot s'arrête 7 s en l'air quand il passe en LAND sans voir de cible, puis descend à la verticale (`PrecLand: Failsafe Measures`, code du tag 4.7.2, `AC_PrecLand_StateMachine.cpp`). C'est le cas de tout LAND hors posé de précision : fin de la mission 3, repli, `/mission/atterrir`, LAND du pilote. Raison : depuis le 22/12, la Pixhawk ne reçoit de cible que pendant `PRECISION_LANDING`. Observé en SITL.

**Testé le 11/12, hors ROS et en SITL sans GPS** (ArduCopter 4.7.2, `config/sitl_sans_gps.parm`, `sitl/banc_sitl.py`). Pas sous ROS 2, jamais en vol. Ces essais précèdent les corrections du 14/12 (liaison, annulation, fraîcheur des mesures, balayage) : à refaire.

| Essai SITL | Résultat (écart vrai, pas EKF) |
|---|---|
| Mission 3 | posé à 4 cm du point de décollage |
| Mission 3, pilote en LOITER à 8 s | `REPRISE_MANUELLE`, plus aucune commande |
| Mission 4, méthode A, ArUco sous le drone | posé à 1 cm de l'ArUco |
| Mission 4, méthode B, ArUco à 14 cm du centre | posé à 4 cm de l'ArUco |
| Mission 4, ArUco à 36 cm, 30 % d'images perdues | posé à 2 cm de l'ArUco |
| Mission 4, ArUco jamais vu | LAND sur place 3 s après le décollage, sans translation |

Réglages dans `config/mission.yaml` : `hauteur_vol` (1,5 m), `duree_stationnaire`, `delai_centrage`. Toutes les sécurités des missions 1 et 2 restent actives (liste plus bas).

## Niveau de preuve au 22/12/2026

| Élément | Niveau |
|---|---|
| Géométrie (pixel → mètres, correction d'attitude, LANDING_TARGET, champ de la caméra) | testé hors ROS |
| Détection ArUco sur images synthétiques, au cm près | testé hors ROS |
| Machine à états des deux missions, cas dégradés | testé hors ROS, puis testé en SITL par `sitl/banc_sitl.py` (pymavlink, sans ROS) |
| Largage par MAV_CMD_DO_GRIPPER sur SERVO5 | testé en SITL (pince simulée) |
| `/mission`, `/vision` simulée, `sitl.launch.py`, avec MAVROS 2.16.0 | testés en SITL sous ROS 2 Jazzy (22/12), missions 1 et 2 |
| `/vision` avec la caméra du Pi, `drone.launch.py` | lancés sur le Pi (11/12) ; premier vol GUIDED avec dérive (log 74) |
| Corrections du 22/12 : relais LANDING_TARGET, `/vision` exigée, garde contre l'éloignement | testées hors ROS, en SITL et sous ROS 2 en SITL, **jamais en vol** |
| Caméra figée, image en erreur | testé hors ROS avec une fausse Picamera2, **pas sur le Pi** |
| Tout le reste | jamais testé en vol |

Le banc SITL fait tourner la même machine à états que le nœud `/mission`, contre le vrai code d'ArduPilot 4.7.2. Résultats : `logs/2026-12-09-campagne-sitl-missions.md`. Il ne teste pas la couche MAVROS : noms de topics, QoS, plugin `landing_target`, service `cmd/command`. Elle a été essayée le 22/12 avec `sitl.launch.py`, sous ROS 2 Jazzy et MAVROS 2.16.0 de RoboStack, pas avec les paquets apt du Pi.

## Comment le drone trouve les ArUco

À 1,5 m, la caméra voit environ ±1,8 m devant et derrière, mais ±1,0 m sur les côtés (valeurs calculées). Raison : l'image est tournée de 90° (`rotation_image_deg`), sa largeur suit donc l'axe avant-arrière du drone. Un ArUco à 2 m devant est en limite de champ et peut ne pas être vu au décollage.

- **Recherche, mission 1 seulement.** Le drone avance à 0,3 m/s sur la ligne de son cap de décollage, jusqu'à 2,5 m. S'il n'a rien vu, il revient au point de décollage et s'y pose.
- **Sans recherche, missions 2 et 4.** L'ArUco doit être en vue dès le décollage. S'il n'est pas vu pendant 3 s, ou si le centrage ne tient pas en `delai_centrage` (30 s) : LAND sur place, sans larguer. Raison : sans recherche, le drone ne doit pas partir en translation.
- **Mémoire.** Chaque ArUco vu est mémorisé en position locale. Cette position ne sert qu'à la recherche, donc en mission 1 : si le drone perd l'ArUco, il y retourne.
- **Approche.** Centrage en GUIDED par consignes de vitesse, à 1,5 m, jusqu'à moins de 20 cm.

**Placement du drone avant le départ :**
- mission 1 : nez vers l'ArUco 0, entre 1 et 2 m ;
- mission 2 : posé sur l'ArUco 0, ArUco 1 collé à côté (testé en SITL avec 0,30 m entre les centres) ;
- mission 3 : pas d'ArUco ;
- mission 4 : posé sur l'ArUco 0.

## Largage (mission 2)

1. Avant l'armement, la mission serre la pince (MAV_CMD_DO_GRIPPER, serrer). Raison : ArduPilot met la pince au neutre au démarrage, pas en position serrée.
2. Au-dessus de l'ArUco 1, descente à 1,0 m sans perdre le centrage.
3. Largage quand l'écart reste sous 10 cm, la vitesse sous 0,15 m/s et la hauteur à 1,0 m ± 15 cm pendant 1 s.
4. Stationnaire de 1,5 s, puis remontée à 1,5 m.

Le servo est sur **MAIN 5** : `config/drone/largueur.parm` (SERVO5_FUNCTION = 28). Les PWM de serrage et de largage sont à mesurer sur le mécanisme.

## Posé

**Méthode A, precision landing (par défaut).** Une fois au-dessus de l'ArUco 0 (`PRECISION_LANDING`), `/mission` relaie à la Pixhawk les mesures de l'ArUco 0 seulement, en LANDING_TARGET. Elle tient le centrage en GUIDED pendant `duree_acquisition` (2,5 s), puis passe en LAND. ArduPilot centre et pose.
- Raison des 2,5 s : ArduPilot met 2 s à initialiser son filtre après la première cible. Sans cette attente, il s'arrête en l'air (`PLND_STRICT 1`) ou descend sans corriger jusqu'à 0,65 m (`PLND_STRICT 0`). Observé en SITL.
- Le relais est coupé dès la sortie de `PRECISION_LANDING`. Raison : avec `PLND_ENABLED 1`, ArduPilot suit la cible dans tout LAND. Avant le 22/12, le relais restait ouvert : un LAND du pilote, de l'opérateur ou d'un repli partait vers l'ArUco (1,2 à 1,5 m en SITL), ou montait à 3 m si l'ArUco n'était plus vu.
- Raisons de la méthode : ArduPilot corrige l'attitude et la latence (`PLND_LAG`), filtre le bruit et gère la cible perdue. Aucun gain à régler côté Pi.
- Prérequis : `config/drone/precland.parm`, plugin `landing_target` de MAVROS (`mavros_extras`) avec `listen_lt: true` (fait par `config/mavros.yaml`).

**Méthode B, descente en GUIDED (repli).** `methode_pose:=B`. Descente centrée, puis LAND sous 0,40 m. Sert si A ne marche pas sur le drone.

## Surveillances, dans tous les états de vol

- **Mode changé par le pilote** : `REPRISE_MANUELLE`, la mission n'envoie plus rien, LANDING_TARGET compris. C'est la reprise par l'inter de mode. Son LAND descend donc sur place, sauf dans un cas, avec `PLND_STRICT 1` : le pilote a repris la main **pendant le posé de précision**, reste plus de 4 s au-dessus de 0,75 m, puis passe en LAND. ArduPilot garde la cible en mémoire 180 s : il remonte de 1,5 m au-dessus d'elle (2,76 m en SITL), attend 7 s, puis descend. Deux parades vérifiées en SITL : `PLND_STRICT 0` (proposé dans `config/drone/vol_interieur_guided.parm`), ou passer en LAND le manche droit légèrement poussé, ce qui annule le precision landing (`LAND_REPOSITION 1`).
- **Dernier `/mavros/state` reçu il y a plus de 2,5 s** (ou Pixhawk déconnectée selon MAVROS) : `PERTE_LIAISON`, la mission n'envoie plus rien. Le seuil part de l'âge réel de l'état. Raisons : MAVROS ne publie cet état qu'au HEARTBEAT, à 1 Hz, et 2,5 s tolèrent un HEARTBEAT manqué ; la mission abandonne avant qu'ArduPilot n'arrête la dernière consigne de vitesse (`GUID_TIMEOUT`, 3 s). Le pilote reprend.
- **Désarmé en vol** : `ECHEC`.
- **Mission de plus de 240 s**, **ArUco non trouvé**, ou **ArUco perdu plus de 3 s en mission 2 ou 4** (sans recherche) : atterrissage sur place, sans larguer.
- **Batterie faible** : posé par le failsafe d'ArduPilot (config de référence : `BATT_LOW_VOLT` 14,4 V tenu `BATT_LOW_TIMER` 10 s, `BATT_FS_LOW_ACT` LAND). Le seuil de `/mission` est désactivé : `tension_atterrissage` vaut 0 dans `mission.yaml` (décision du 14/12). Raisons : il ferait doublon, et sans filtrage, un creux de tension en montée suffirait à le déclencher. S'il est remis, `/mission` prend `cell_voltage` seulement s'il donne une tension par élément ; sinon, la tension du pack divisée par `nb_elements_batterie`.
- **ArUco perdu plus de 3 s** pendant l'approche ou la descente : retour en recherche (position mémorisée).
- **Drone qui s'éloigne de la cible** : garde écrite le 22/12, **inactive par défaut** (section suivante).

## Garde contre l'éloignement (`glissement_max`, inactive)

Elle vise le vol du log 74 : rotation de la caméra fausse, position EKF figée, et rien n'arrêtait le drone. `glissement_max` l'active (m, 0 = inactive, valeur par défaut). Elle surveille trois choses :
- **L'ArUco semble se déplacer** de plus de `glissement_max` pendant l'approche ou la descente. Il est posé au sol : la rotation de la caméra, le cap ou la position EKF est faux.
- **La position EKF suit moins de 60 % du déplacement demandé**, jugé sur 4 s et à partir de 0,3 m : l'EKF ne voit pas le mouvement.
- **La vitesse EKF dépasse deux fois la plus grande vitesse commandée** : le flux perdu en plein mouvement emballe l'EKF au lieu de le figer.

**Réaction : descente à plat jusqu'au sol**, puis désarmement sans forçage. La mission reste en GUIDED et demande une assiette nulle, à `WP_SPD_DN` (0,5 m/s sur le drone), par `/mavros/setpoint_raw/attitude`. Raison : LAND garde l'inclinaison en cours. Avec un EKF aveugle, il laisse filer le drone, puis ne reconnaît pas le sol et garde les moteurs armés. Si le drone n'est pas au sol en 10 s, la mission passe en LAND.

Essais SITL du 22/12, `glissement_max` à 0,30 m, dans l'espace libre du simulateur. Distance vraie parcourue à partir de la panne (le flux nul s'obtient en vol avec `FLOW_FXSCALER` et `FLOW_FYSCALER` à −1000, la qualité restant bonne) :

| Panne | Sans garde | Avec garde |
|---|---|---|
| Rotation fausse de 180° ou 90°, EKF bon | erre jusqu'à 4,2 m, pendant 240 s | posé à moins de 1 m du départ |
| Flux nul dès le début de l'approche | 369 m | 1,5 à 2,7 m |
| Flux nul dès le début de la recherche | 180 m | 2,9 m |
| Flux nul en plein balayage (0,3 m/s), 6 essais | 174 m | 4,1 à 6,6 m |
| Flux nul pendant la descente de largage | 107 m | 1,8 et 1,9 m |

Limites :
- **Le pilote reste la première sécurité.** La garde met 2 à 5 s à voir une perte du flux. Le drone parcourt alors 1,5 à 6,6 m : elle limite l'écart, elle ne garantit pas de rester dans la volière. Reprendre la main dès que le drone part.
- Mission 3 : aucun déplacement n'est demandé, un EKF figé y est donc invisible.
- L'ArUco doit être fixe. La garde ne convient pas à un ArUco porté par le robot PULL-E en mouvement.
- Pendant le LAND du posé de précision, ArduPilot pilote seul : la garde ne surveille plus.

Avant de l'activer : à la fin de chaque approche, garde active ou non, `/mission` journalise le glissement maximal, la part suivie minimale et la vitesse EKF maximale. Relever ces valeurs sur quelques vols sains. En SITL, sur 18 vols sains, dont 2 sous ROS 2 : 0,11 m, 90 % et 0,41 m/s au pire, aucun déclenchement. Les seuils sont 0,30 m, 60 % et 0,60 m/s. Le plus serré est le suivi : un drone qui répond 0,3 s plus tard qu'en SITL descend à 63 %. Si le vol réel est proche du SITL, ajouter `glissement_max: 0.30` à la section `mission` de `config/mission.yaml` (**proposé**, non essayé en vol).

## Sur le Pi 5

```bash
sudo apt install ros-jazzy-mavros ros-jazzy-mavros-extras ros-jazzy-cv-bridge \
                 ros-jazzy-geographic-msgs python3-opencv
cd ~/droneload-p4-navigation
colcon build --symlink-install --packages-select droneload_mission
source install/setup.bash
ros2 launch droneload_mission drone.launch.py mission:=1      # ou mission:=2, 3, 4
# dans un autre terminal, drone en place (mission 1 : nez vers l'ArUco 0 ; missions 2 et 4 : posé sur l'ArUco 0), pilote prêt :
ros2 service call /mission/demarrer std_srvs/srv/Trigger
```

Argument obligatoire avec la caméra du Pi : `fichier_calibration:=/chemin/calibration_imx708_2026-12-09.yaml`. Sans lui, `/vision` refuse de démarrer. Raison : sans calibration, l'écart est faux d'environ 8 cm à 1,5 m, sans que rien ne le signale.

Arguments utiles : `methode_pose:=B`, `gcs_url:=udp://@IP_DU_PC:14550` (Mission Planner en Wi-Fi), `source:=v4l2`.

`/mission/demarrer` répond `success: false`, sans rien retenir, dans trois cas :
- MAVROS n'est pas connecté à la Pixhawk. Raison : un démarrage retenu sans liaison partirait au retour de la liaison, sans nouvelle demande ;
- `/vision` ne tourne pas, pour les missions 1, 2 et 4 (contrat v5) : rien sur `/vision/etat` depuis 1 s, ou un texte « ERREUR ». Raison : le drone décollerait pour chercher l'ArUco à l'aveugle. La réponse donne la cause. Si `/vision` s'arrête après la demande, `/mission` n'arme pas et finit en `ECHEC` au bout de `delai_armement` (30 s). La mission 3 n'utilise pas la vision et démarre sans elle ;
- la mission est déjà lancée ou finie.

Pannes de la vision (contrat v5, `docs/interface-vision-mission.md`) :
- la caméra ne s'ouvre pas, ou ne rend plus d'image pendant 2 s (10 s au démarrage) : `/vision` publie « ERREUR caméra : … » sur `/vision/etat`, puis s'arrête. Raison du délai : Picamera2 attend une image sans limite de temps, une caméra figée restait donc silencieuse ;
- une image dont le traitement échoue : journalisée puis sautée. 15 de suite : « ERREUR traitement : … », puis arrêt ;
- le reste du lancement continue : en vol, couper aussi `/mission` et MAVROS serait plus dangereux. Rien ne relance `/vision`, il faut relancer le launch.

Suivi pendant le vol : `/mission/etat` et `/vision/etat`. `/mission/etat` n'est publié qu'aux changements d'état, en TRANSIENT_LOCAL. Raison : un abonné qui arrive après coup reçoit quand même les derniers états. Avec `ros2 topic echo`, ajouter `--qos-durability transient_local --qos-reliability reliable`.

Atterrissage demandé par l'opérateur : `ros2 service call /mission/atterrir std_srvs/srv/Trigger`. La réponse dit ce qui est fait :
- en vol : LAND sur place, sans larguer ;
- avant l'armement : mission `ANNULEE`, rien n'est envoyé à la Pixhawk ;
- pendant `ARMEMENT` : état `ANNULATION`. L'armement peut prendre après la demande, car l'état armé n'arrive qu'au HEARTBEAT suivant. Vu armé, `/mission` envoie un désarmement sans forçage, répété jusqu'à confirmation. Raison du non-forçage : ArduPilot refuse alors de désarmer un drone qui n'est pas posé. Vu désarmé, liaison tenue, pendant 6 s (`attente_annulation` : accusé MAVROS 5 s, plus un HEARTBEAT) : `ANNULEE`. Vu armé dans un autre mode que GUIDED : `REPRISE_MANUELLE`, rien n'est envoyé, car le pilote ou un failsafe a la main. Rien de conclu 30 s après la demande (`delai_armement`) : `ECHEC`, désarmer à la radio ;
- mission finie, posé ou annulation déjà en cours : `success: false`, rien ne change.

Réinitialisation entre deux tentatives : `ros2 service call /mission/reinitialiser std_srvs/srv/Trigger`. Remet la mission en `ATTENTE` sans couper MAVROS ni `/vision` (utile pendant les 15 min d'épreuve sans pause du chronomètre). Refusé si la mission tourne encore, si MAVROS n'est pas connecté à la Pixhawk ou si le drone est encore armé. Ne fait pas décoller : un nouvel appel à `/mission/demarrer` reste obligatoire.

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
ros2 launch droneload_mission sitl.launch.py mission:=2 cibles:="[1, 0.30, 0.0, 0, 0.0, 0.0]"
ros2 launch droneload_mission sitl.launch.py mission:=3
ros2 launch droneload_mission sitl.launch.py mission:=4      # ArUco 0 simulé sous le drone
ros2 service call /mission/demarrer std_srvs/srv/Trigger
```

Sans ROS : `python3 sitl/banc_sitl.py src/droneload_mission --mission 2` (ou `--mission 3`, `--mission 4`).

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
10. `PLND_STRICT` réellement chargé : `ros2 param get /mavros/param PLND_STRICT`. « Parameter not set » : MAVROS n'a pas fini de lire les paramètres, réessayer. La config de référence dit 1, `config/drone/vol_interieur_guided.parm` propose 0. Avec 1, tout LAND sans cible attend 7 s en l'air, et un LAND du pilote peut remonter (section « Surveillances »).
11. Avant d'activer la garde : `ros2 param get /mavros/param GUID_OPTIONS` doit rendre 0, comme dans la config de référence. Raison : la descente à plat envoie une poussée nulle, lue comme une vitesse de descente. Avec le bit 3 (`ThrustAsThrust`), elle **couperait les gaz en l'air**.
