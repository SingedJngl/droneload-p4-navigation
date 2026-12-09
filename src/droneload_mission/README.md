# droneload_mission

Objectif du rendu PPE : le drone décolle, trouve l'ArUco 0, se centre dessus et s'y pose, sans pilote.

## Niveau de preuve au 09/12/2026

| Élément | Niveau |
|---|---|
| Géométrie (pixel → mètres, correction d'attitude, LANDING_TARGET) | testé hors ROS |
| Détection ArUco sur images synthétiques, au cm près | testé hors ROS |
| Machine à états, méthodes A et B, cas dégradés | testé hors ROS, puis testé en SITL par `sitl/banc_sitl.py` (pymavlink, sans ROS) |
| Nœuds `/vision`, `/mission`, `/vision` simulée, launch files | **écrits, jamais lancés sous ROS 2** |
| Tout le reste | jamais testé en vol |

Le banc SITL fait tourner la même machine à états que le nœud `/mission`, contre le vrai code d'ArduPilot 4.7.2. Il ne teste pas la couche MAVROS : noms de topics, QoS, plugin `landing_target`. C'est le premier essai à faire avec ROS.

## Les deux méthodes de centrage

**Méthode A, Precision Landing (par défaut).** `/mission` relaie chaque mesure de la vision à la Pixhawk en LANDING_TARGET, puis passe en LAND. ArduPilot centre et pose.
- Raisons : ArduPilot corrige lui-même l'attitude et la latence (`PLND_LAG`), filtre le bruit (Kalman) et gère la cible perdue (`PLND_STRICT`, `PLND_RET_MAX`). Aucun gain à régler côté Pi.
- Prérequis : `config/drone/precland.parm` chargé, plugin `landing_target` de MAVROS (`mavros_extras`) avec `listen_lt: true` (fait par `config/mavros.yaml`).

**Méthode B, centrage en GUIDED (repli).** `/mission` corrige l'écart par consignes de vitesse, descend en restant centrée, puis passe en LAND sous 0,40 m.
- Sert si A ne marche pas sur le drone (plugin absent, comportement de LAND inattendu).
- Gains proposés, à régler en vol : `gain_xy`, `vitesse_xy_max`, `vitesse_descente`.

On change de méthode sans recompiler : `methode:=B` au lancement.

## Nœuds

| Nœud | Rôle |
|---|---|
| `/vision` | Détecte l'ArUco (Picamera2, topic ROS ou webcam), publie `/vision/cible`, `/vision/etat` et le flux annoté |
| `/vision` simulée (`vision_simulee`) | Remplace `/vision` en SITL sans caméra : cible fixe, bruit 3 cm |
| `/mission` | Machine à états, appels MAVROS, relais LANDING_TARGET en méthode A |

Contrat entre les deux : `docs/interface-vision-mission.md`.

Séquence : `ATTENTE → ORIGINE → GUIDED → ARMEMENT → DECOLLAGE → RECHERCHE → CENTRAGE → (DESCENTE, méthode B) → ATTERRISSAGE → TERMINEE`.

Surveillances, dans tous les états de vol :
- **Mode changé par le pilote** : la mission passe en `REPRISE_MANUELLE` et n'envoie plus rien. C'est la reprise par l'inter de mode.
- **Plus d'état MAVROS pendant 2 s** : `PERTE_LIAISON`. ArduPilot arrête les consignes de vitesse au bout de 3 s ; le pilote reprend.
- **Désarmé en vol** : `ECHEC`.
- **Batterie sous 3,5 V par élément** ou **mission de plus de 240 s** : atterrissage sur place.
- **Cible jamais vue pendant 30 s** : atterrissage sur place. **Cible perdue plus de 3 s** pendant le centrage (B) : retour en recherche.

## Sur le Pi 5

```bash
sudo apt install ros-jazzy-mavros ros-jazzy-mavros-extras ros-jazzy-cv-bridge \
                 ros-jazzy-geographic-msgs python3-opencv
cd ~/droneload-p4-navigation
colcon build --symlink-install --packages-select droneload_mission
source install/setup.bash
ros2 launch droneload_mission drone.launch.py
# dans un autre terminal, drone posé sur la zone, pilote prêt :
ros2 service call /mission/demarrer std_srvs/srv/Trigger
```

Arguments utiles : `methode:=B`, `fichier_calibration:=/chemin/calib.yaml`, `gcs_url:=udp://@IP_DU_PC:14550` (Mission Planner en Wi-Fi), `source:=v4l2`.

Suivi pendant le vol : `/mission/etat` et `/vision/etat`. Atterrissage demandé par l'opérateur : `ros2 service call /mission/atterrir std_srvs/srv/Trigger`.

**Picamera2 sous Ubuntu 24.04 : à vérifier.** Picamera2 et la version de libcamera pour le Pi 5 sont fournies par Raspberry Pi OS, pas par Ubuntu. Si P3 a déjà une capture qui marche sur le Pi, garder sa méthode : publier l'image en `sensor_msgs/Image` et lancer `source:=ros`.

## En SITL

ArduPilot à part, comme dans `sitl/README.md` (SITL sans Gazebo, `config/sitl_sans_gps.parm`), puis :

```bash
ros2 launch droneload_mission sitl.launch.py                # vision simulée, méthode A
ros2 launch droneload_mission sitl.launch.py methode:=B
ros2 service call /mission/demarrer std_srvs/srv/Trigger
```

Sans ROS, la machine à états seule : `python3 sitl/banc_sitl.py src/droneload_mission --methode A`.

## Tests hors ROS

```bash
cd src/droneload_mission && python3 -m pytest -q test/
```

## À mesurer ou vérifier avant le premier vol commandé par le Pi

1. `position_camera` sur le drone (centre du châssis → centre de l'objectif).
2. `rotation_image_deg` : poser l'ArUco devant le drone, lire `/vision/etat`. « avant +… cm » doit être positif. Sinon, tourner de 90° en 90° jusqu'à ce que ce soit vrai.
3. Calibration au damier de P3, au format camera_info (`fichier_calibration`). Sans elle, la distorsion du grand angle fausse l'écart au bord de l'image.
4. Le topic du télémètre : `ros2 topic list | grep distance_sensor`. Sans lui, la vision prend la hauteur par la taille de l'ArUco (`taille_marqueur` doit être la vraie taille imprimée).
5. `/mavros/landing_target/raw` existe (méthode A).
6. `PLND_LAG` : la latence de la vision, lue dans les logs de `/vision` (médiane de détection, toutes les 5 s).
