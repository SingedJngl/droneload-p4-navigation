# Contrat d'interface /vision vers /mission

Ce fichier fixe ce que le nœud de vision (P3) publie et ce que le nœud de mission (P4) attend. Il se modifie par pull request relue par les deux pôles, avant de toucher au code.

Version 5, **proposée le 22/12/2026, à relire par P3 et P4**. `/vision/etat` entre dans le contrat : `/mission` l'exige avant d'armer. La version fixe aussi le délai au bout duquel une caméra muette est en panne, et ce que fait `/vision` d'une image en erreur (section « Démarrage et pannes »). Le format de `/vision/cible` ne change pas.

Version 4, du 10/12/2026 soir. Elle fixe le comportement de `/vision` au démarrage et en cas de panne de caméra (section « Démarrage et pannes »). Le format des topics ne change pas.

Version 3, du 09/12/2026 après-midi. Elle ajoute un topic par identifiant d'ArUco, parce que la mission 2 vise deux marqueurs (largage sur l'ArUco 1, posé sur l'ArUco 0) et doit savoir lequel elle voit. `/vision/cible` reste inchangé pour les nœuds qui l'utilisent déjà.

Version 2 : repère, sens de z et fréquence.

## Topics

| Topic | Contenu |
|---|---|
| `/vision/cible_<id>` (ex. `/vision/cible_0`, `/vision/cible_1`) | écart vers l'ArUco `<id>`, publié à chaque image où il est vu |
| `/vision/cible` | écart vers l'ArUco accepté le plus proche du centre de l'image (version 2, inchangé) |

Les deux ont le même format :

| Champ | Valeur |
|---|---|
| Nom | `/vision/cible_<id>` ou `/vision/cible` |
| Type | `geometry_msgs/msg/PointStamped` |
| Contenu | écart cible − centre du drone, en mètres |
| Repère (`header.frame_id`) | `base_link` : x vers l'avant du drone, y vers la gauche, z vers le haut (FLU) |
| `point.z` | moins la hauteur utilisée pour la conversion (négatif : la cible est sous le drone) |
| Horodatage | instant de la capture de l'image, pas de la publication |
| Fréquence | 10 Hz au moins quand la cible est vue |

## Règles

- Aucun message pendant 0,5 s signifie « cible non vue ». Le nœud de vision ne publie rien quand il ne détecte rien : il n'envoie pas de zéro.
- L'écart est en mètres, converti par la vision à partir de la hauteur mesurée (télémètre, ou taille de l'ArUco en secours). `/mission` ne reçoit jamais de pixels.
- L'écart n'est **pas** corrigé du roulis et du tangage. Raison : en méthode A, ArduPilot fait lui-même cette correction avec l'attitude au moment de la mesure ; la corriger aussi dans la vision la compterait deux fois. En méthode B, `/mission` la fait avec l'attitude datée de la capture.
- La position de la caméra par rapport au centre du drone est incluse dans l'écart. Elle est écrite une seule fois, dans `config/mission.yaml` (`position_camera`), et lue par les deux nœuds.
- Seuls les ids attendus sont publiés (`ids_acceptes` : 0 et 1 pour les démonstrations). Sur `/vision/cible`, quand plusieurs sont vus, la vision publie le plus proche du centre de l'image. Sur `/vision/cible_<id>`, chacun est publié sur son topic.
- La règle des 0,5 s sans message vaut topic par topic : l'ArUco 1 peut être perdu pendant que l'ArUco 0 est vu.

## Démarrage et pannes

- Avec la caméra du Pi (`source: picamera2`), `/vision` refuse de démarrer sans `fichier_calibration`, ou si la calibration a été faite dans un autre mode capteur ou avec une autre position de lentille. Raison : sans la bonne calibration, l'écart est faux d'environ 8 cm à 1,5 m, sans que rien ne le signale.
- Si la caméra ne s'ouvre pas ou cesse de répondre, `/vision` publie « ERREUR caméra : … » sur `/vision/etat`, puis s'arrête avec le code de sortie 1. « Cesse de répondre » veut dire : aucune image pendant 2 s, ou pendant 10 s au démarrage. Raison : l'attente d'une image n'a pas de limite de temps dans Picamera2. Sans ce délai, une caméra figée ne se voit pas. Il ne s'applique pas aux images reçues par un topic (Gazebo) : le simulateur peut être en pause.
- Une image dont le traitement échoue est journalisée, puis sautée. Raison : une erreur isolée ne doit pas couper la vision en vol. Après 15 images en erreur de suite (1 s à 15 images/s), `/vision` publie « ERREUR traitement : … » et s'arrête de la même façon.
- Le reste du lancement continue. Raison : en vol, arrêter aussi `/mission` et MAVROS serait plus dangereux que de perdre la vision ; `/mission` traite la fin des messages comme une cible perdue.
- `/vision/etat` est publié à chaque image traitée, ArUco vu ou non. Aucun message pendant 1 s, ou un texte qui commence par « ERREUR », signifie que la vision ne tourne pas.
- Pour une mission qui vise un ArUco (1, 2 et 4), `/mission` exige que la vision tourne : sinon, `/mission/demarrer` est refusé et l'armement n'est pas demandé. Raison : sans vision, le drone décollerait, chercherait à l'aveugle, puis se poserait. La mission 3 n'utilise pas la vision et n'exige rien.
- La vision simulée (`vision_simulee`) suit la même règle : elle publie `/vision/etat` à sa cadence, même avant la première position de la Pixhawk.

## Topics d'affichage (hors contrat)

- `/vision/etat` (`std_msgs/String`) : texte de la détection, pour l'affichage imposé par le règlement. Seuls sa cadence et le préfixe « ERREUR » font partie du contrat (section « Démarrage et pannes »).
- `/vision/image_annotee/compressed` (`sensor_msgs/CompressedImage`) : flux annoté, demi-résolution, 5 Hz.

## À fixer

- Identité des images A3 du concours (cibles et leurres) : le topic par identifiant marche pour les ArUco, pas encore pour les images.
- Indice de confiance de la détection.
