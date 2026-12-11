# Passation : calibration de la caméra IMX708 Wide sur le Pi 5 (DroneLoad)

> **Passation terminée (archive).** Calibration faite le 09/12/2026 : `~/calib_imx708/calibration_imx708_2026-12-09.yaml`. La branche `feat/calibration-camera` est fusionnée dans `main` : ne pas la reprendre. ArUco de test : 38 mm par case, carré noir de 228 mm (pas 38 mm). Consignes actuelles du Pi : section « Sur le Pi 5 du drone » du `CLAUDE.md` à la racine. Ce fichier ne sert plus que d'historique et de liste des pièges.

À coller au début d'une session Claude Code lancée sur le Pi, ou à garder dans `scripts/vision_pi/CLAUDE.md` du dépôt (le fichier y est déjà). Rédaction en français, phrases courtes, chaque choix technique suivi de sa raison. Ne rien présenter comme validé sans mesure.

## Objectif

Produire `calibration.yaml` (focale, centre optique, distorsion), valide pour la caméra montée sur le drone, puis vérifier une distance connue. Raison : la vision mesurait 2,05 m au lieu de 1,80 m (ArUco au sol à 1 m devant, caméra à 1,50 m), puis 16 cm au lieu de 75 cm.

## Matériel et réglages figés

- Raspberry Pi 5, Raspberry Pi Camera Module 3 **Wide** (IMX708, focale 2,75 mm, pixels de 1,4 µm), Picamera2 et libcamera.
- Champ de la fiche : **102° en horizontal**, 67° en vertical, 120° en diagonale. Le code raisonne sur la largeur : 102°, jamais 120°.
- **Mode capteur 2304 × 1296** (binning 2 × 2, plein champ), imposé par `raw={"size": (2304, 1296)}`. Le mode natif 1536 × 864 de l'IMX708 est recadré au centre (3072 × 1728 pixels du capteur, 2/3 du champ, ≈ 76° en horizontal) : interdit.
- Images : 1536 × 864 pour la calibration et pour `/vision`, 2304 × 1296 pour `vision_aruco.py`. Même champ, la focale suit l'échelle (× 1,5).
- **Mise au point manuelle fixe à 0,8 dioptrie** (net d'environ 0,6 m à l'infini). L'autofocus continu déplace la focale : interdit.
- Focale attendue d'après la fiche, en plein champ : ≈ **655 px à 1536 px de large**, ≈ 982 px à 2304 px. Une calibration qui s'écarte de plus de 10 % est suspecte.
- Changer le mode capteur, la mise au point, le format 16:9 ou démonter la caméra impose de recalibrer.

## Code

- Dépôt public `https://github.com/SingedJngl/droneload-p4-navigation`, branche **`feat/calibration-camera`** (sur la base de `feat/mission-centrage`). Ne pas pousser sur `main`. Une PR demande l'accord de Tom.
- `scripts/vision_pi/calibrer_camera.py` : lanceur hors ROS de `src/droneload_mission/droneload_mission/calibration_camera.py` (seul exemplaire du code). Sous-commandes `capturer`, `calibrer`, `verifier`.
- `scripts/vision_pi/vision_aruco.py` : programme de test ArUco d'Alvaro (P3), corrigé pour lire `calibration.yaml`. PnP `SOLVEPNP_IPPE_SQUARE` sur des points corrigés de la distorsion.
- Nœud ROS `/vision` : `fichier_calibration`, `taille_capteur`, `position_lentille` dans `src/droneload_mission/config/mission.yaml`.
- Tests hors ROS : `cd src/droneload_mission && python3 -m pytest -q test/` (44 tests, images synthétiques ; ils passaient au commit `024cc49`).

## Mesures fixées par Tom (09/12/2026)

- Damier : **9 × 6 coins intérieurs** (10 × 7 cases), **cases de 34 mm** (défaut de `--cote`).
- ArUco 0 et 1 de test : **carré noir de 38 mm** (`--taille 0.038`). Les ArUco du règlement font 20 cm. Le damier et l'ArUco ne se mélangent jamais : le damier calibre la caméra, la taille de l'ArUco donne la distance.

## Pièges déjà trouvés

1. **Programme d'Alvaro** : `FOCAL_PX_FULL = 3386`, focale de la Camera Module 3 *standard* (4,74 mm). La Wide vaut ≈ 1 964 px à 4 608 px de large. Il déclarait aussi des ArUco de 10 cm (réels : 38 mm), sans distorsion, avec l'autofocus continu. La touche « c » recalibrait la focale sur un marqueur supposé à 168 cm et de 10 cm : les deux erreurs se compensent sur l'axe seulement.
2. **Damier posé à plat** : sans vues inclinées, focale et distance se compensent. L'erreur de reprojection reste faible, mais fx est fausse (synthétique : 694 et 838 px au lieu de 655). Corrigé : `capturer` exige 15 vues inclinées de plus de 20° ; `calibrer` refuse d'écrire avec moins de 5 vues inclinées ou fx à plus de 10 % de la fiche (`--forcer` pour passer outre, à éviter).
3. **« Damier non vu » à 1 m** : le pré-test `CALIB_CB_FAST_CHECK` rejetait un damier visible. Corrigé (`findChessboardCornersSB` à demi-résolution). Le damier doit être entier dans l'image et entouré d'une marge blanche.
4. **102° contre 120°** : 120° est la diagonale.
5. **Mode recadré** : voir les réglages figés.
6. **16 cm affichés pour 75 cm** (09/12, non résolu) : rapport 0,21. Hypothèses, dans l'ordre : `--taille 0.038` donné pour un marqueur de 20 cm (rapport 0,19) ; calibration faite sur damier à plat (focale fausse) ; valeur lue = X ou Y et pas la distance. Demander la commande exacte, la ligne affichée et la sortie de `calibrer`.

## Étapes restantes

1. `cd ~/droneload-p4-navigation && git fetch && git checkout feat/calibration-camera && git pull`. Vérifier `python3 -c "import picamera2, cv2, yaml; print(cv2.__version__)"` (OpenCV ≥ 4.7 pour `ArucoDetector` dans `vision_aruco.py`).
2. Arrêter tout autre programme qui tient la caméra.
3. Capture **neuve**, dans un nouveau dossier : `python3 scripts/vision_pi/calibrer_camera.py capturer --dossier ~/calib_imx708_v2` (ajouter `--apercu` avec un écran). Damier tenu à la main entre 0,6 et 1,5 m, dans les quatre coins et sur les bords, incliné de 20 à 45° dans tous les sens. 40 vues dont 15 inclinées. Vérifier dans `capture.json` : `mode_capteur` = [2304, 1296], `scaler_crop` de largeur ≈ 4608.
4. `python3 scripts/vision_pi/calibrer_camera.py calibrer --dossier ~/calib_imx708_v2`. Garder toute la sortie (tableau des trois modèles, vues inclinées, fx et écart à la fiche). Regarder `calibration_controle.jpg` : lignes droites.
5. Vérification au damier : `python3 scripts/vision_pi/calibrer_camera.py verifier --calibration ~/calib_imx708_v2/calibration.yaml`, damier à une distance mesurée au mètre ruban.
6. Vérification ArUco : `python3 scripts/vision_pi/vision_aruco.py --calibration ~/calib_imx708_v2/calibration.yaml --taille <côté du carré noir mesuré, en m> --sans-ecran`. Scène de référence : ArUco au sol à 1 m devant, caméra à 1,50 m, attendu 1,80 m. Refaire aussi la scène des 75 cm.
7. Si un résultat sort des critères : diagnostiquer avant de toucher au code, ajouter un test de régression dans `test/test_calibration_camera.py`, commit sur `feat/calibration-camera` (messages en français).

## Critères d'acceptation

- Validation croisée < 0,5 px.
- Au moins 5 vues inclinées de plus de 20° (15 visées) et les quatre coins de l'image couverts.
- fx à moins de 10 % de 655 px (à 1536 px), champ horizontal calculé proche de 102°.
- Distance au damier à ± 1 % du mètre ruban. Distance à l'ArUco à ± 3 cm de 1,80 m avec un marqueur de 20 cm ; quelques cm de bruit de plus avec 38 mm (≈ 21 px de côté à 1,80 m).

## Rapport de fin de projet

Le fichier est hors du Pi (`knowledge/claude/rapport-fin-projet-points.md` du projet Claude). Préparer pour Tom un bloc à coller :

- **Annexe B, paragraphe « Résultats sur le drone »** : date, nombre de vues gardées et inclinées, modèle retenu, erreur RMS et validation croisée (px), fx (px) et écart à la fiche, champ H × V, distance damier mesurée contre mètre ruban, distance ArUco mesurée contre 1,80 m (taille du marqueur).
- **Point 7, « Vérification » et « Statut »** : cause retenue des 2,05 m et des 16 cm, avec la mesure qui la prouve ; statut « Corrigé et vérifié » seulement si les critères sont atteints. Mettre à jour la ligne 7 du tableau de statut en tête du rapport.
- Format du rapport : symptôme → mesure → cause → correction → statut.
