# Contrat d'interface /vision vers /mission

Ce fichier fixe ce que le nœud de vision (P3) publie et ce que le nœud de mission (P4) attend. Il se modifie par pull request relue par les deux pôles, avant de toucher au code.

Version 2, du 09/12/2026. Elle précise la version 1 : repère, sens de z et fréquence. Elle ne change ni le nom ni le type du topic.

## Topic

| Champ | Valeur |
|---|---|
| Nom | `/vision/cible` |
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
- Seuls les ids attendus sont publiés (`ids_acceptes`, ArUco 0 pour la démonstration). Quand plusieurs sont vus, la vision publie le plus proche du centre de l'image.

## Topics d'affichage (hors contrat)

- `/vision/etat` (`std_msgs/String`) : texte de la détection, pour l'affichage imposé par le règlement.
- `/vision/image_annotee/compressed` (`sensor_msgs/CompressedImage`) : flux annoté, demi-résolution, 5 Hz.

## À fixer

- Identité de la cible (images A3 du concours) : le règlement 2027 impose de distinguer plusieurs cibles et des leurres, ce que `PointStamped` seul ne porte pas.
- Indice de confiance de la détection.
