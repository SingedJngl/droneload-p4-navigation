"""Calibration intrinsèque de la caméra au damier (P3-04), sans ROS.

Trois commandes, à lancer sur le Pi 5 avec la caméra montée sur le drone :

    calibrer_camera capturer  --dossier ~/calib_imx708
    calibrer_camera calibrer  --dossier ~/calib_imx708 --sortie ~/calib_imx708/calibration.yaml
    calibrer_camera verifier  --calibration ~/calib_imx708/calibration.yaml --aruco 0.20

`capturer` ouvre la caméra exactement comme le nœud /vision (même résolution, même mode
capteur, même mise au point) et enregistre une image chaque fois que le damier est immobile
dans une position nouvelle. `calibrer` estime trois modèles de distorsion, garde celui qui
reprojette le mieux des vues qu'il n'a pas vues, et écrit un fichier camera_info lu par
/vision (`fichier_calibration`). `verifier` mesure une distance au damier ou à un ArUco, à
comparer au mètre ruban.

Compatible OpenCV 4.6 (apt d'Ubuntu 24.04) et OpenCV ≥ 4.7.
"""

import argparse
import datetime
import glob
import json
import math
import os
import pathlib
import sys
import time

import cv2
import numpy as np

# Réglages de capture partagés avec /vision (mission.yaml). Les changer d'un côté impose de
# refaire la calibration : la focale en pixels dépend du mode capteur et de la mise au point.
LARGEUR, HAUTEUR = 1536, 864
TAILLE_CAPTEUR = (2304, 1296)     # IMX708 binning 2×2 sur tout le capteur. Le mode 1536 × 864
#                                   natif est recadré au centre (2/3 du champ) : à éviter.
POSITION_LENTILLE = 0.8           # dioptries (1/m) : mise au point fixe vers 1,25 m, net de ~0,6 m à l'infini
MODELES = ("plumb_bob", "rational_polynomial", "equidistant")
FOCALE_FICHE_PX = 2.75e-3 / 1.4e-6 / 4608   # fx attendu par pixel de largeur, plein champ (≈ 0,426)
INCLINAISON_MIN_DEG = 20.0                  # une vue « inclinée » au sens de la calibration
CRITERE_ITER = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-12)


# --------------------------------------------------------------------- caméra

def ouvrir_camera(source="picamera2", largeur=LARGEUR, hauteur=HAUTEUR, cadence=15.0,
                  taille_capteur=TAILLE_CAPTEUR, position_lentille=POSITION_LENTILLE, indice=0):
    """Renvoie (générateur d'images BGR, dictionnaire décrivant la capture)."""
    if source == "picamera2":
        from picamera2 import Picamera2
        cam = Picamera2()
        controles = {"FrameRate": float(cadence)}
        if "LensPosition" in cam.camera_controls and position_lentille is not None:
            from libcamera import controls
            controles.update(AfMode=controls.AfModeEnum.Manual, LensPosition=float(position_lentille))
        config = cam.create_video_configuration(
            main={"size": (largeur, hauteur), "format": "RGB888"},
            raw={"size": tuple(taille_capteur)} if taille_capteur else None,
            controls=controles)
        cam.configure(config)
        cam.start()
        time.sleep(1.0)                                    # laisser l'AE converger
        meta = cam.capture_metadata()
        info = {
            "source": "picamera2",
            "capteur": cam.camera_properties.get("Model", "?"),
            "mode_capteur": list(cam.camera_configuration()["raw"]["size"]),
            "scaler_crop": list(meta.get("ScalerCrop", [])),
            "position_lentille": meta.get("LensPosition"),
        }

        def images():
            try:
                while True:
                    yield cam.capture_array("main")        # RGB888 de Picamera2 = BGR en mémoire
            finally:
                cam.stop()
        return images(), info

    cap = cv2.VideoCapture(int(indice))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, largeur)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)

    def images():
        try:
            while True:
                ok, image = cap.read()
                if ok:
                    yield image
        finally:
            cap.release()
    return images(), {"source": "v4l2", "indice": int(indice)}


# --------------------------------------------------------------------- damier

def points_damier(colonnes, lignes, cote):
    """Coins intérieurs du damier dans son plan (z = 0), en mètres, N × 3."""
    objp = np.zeros((colonnes * lignes, 3), np.float64)
    objp[:, :2] = np.mgrid[0:colonnes, 0:lignes].T.reshape(-1, 2) * cote
    return objp


def detecter_damier(gris, motif):
    """Coins intérieurs à la précision sous-pixel (N × 2) ou None.

    findChessboardCornersSB est plus précis et plus robuste au flou que l'ancien détecteur ;
    l'ancien sert de repli."""
    if hasattr(cv2, "findChessboardCornersSB"):
        ok, coins = cv2.findChessboardCornersSB(
            gris, motif, flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY)
        if ok:
            return coins.reshape(-1, 2).astype(np.float64)
    ok, coins = cv2.findChessboardCorners(
        gris, motif, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    coins = cv2.cornerSubPix(gris, coins, (5, 5), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 50, 1e-3))
    return coins.reshape(-1, 2).astype(np.float64)


def vu_rapide(gris, motif):
    """Le damier est-il dans l'image ? Test sans précision sous-pixel, sur image réduite."""
    if hasattr(cv2, "findChessboardCornersSB"):
        ok, _ = cv2.findChessboardCornersSB(gris, motif, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            return True
    ok, _ = cv2.findChessboardCorners(
        gris, motif, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    return bool(ok)


def motifs_voisins(motif):
    """Erreurs de comptage courantes : cases au lieu de coins, colonnes et lignes inversées."""
    c, l = motif
    return [m for m in [(c - 1, l - 1), (c + 1, l + 1), (l, c), (c - 1, l), (c, l - 1)]
            if m != motif and min(m) >= 3]


def descripteur_vue(coins, motif, largeur, hauteur):
    """Position, taille et inclinaison du damier dans l'image, chacune ramenée vers [0, 1].
    Sert à n'enregistrer que des vues différentes les unes des autres."""
    c, l = motif
    g = coins.reshape(l, c, 2)
    hg, hd, bd, bg = g[0, 0], g[0, -1], g[-1, -1], g[-1, 0]
    centre = coins.mean(axis=0)
    aire = cv2.contourArea(np.array([hg, hd, bd, bg], np.float32))
    # Perspective : rapport des côtés opposés (1 si le damier est face à la caméra).
    rh = np.linalg.norm(hd - hg) / max(np.linalg.norm(bd - bg), 1e-6)
    rv = np.linalg.norm(bg - hg) / max(np.linalg.norm(bd - hd), 1e-6)
    return np.array([centre[0] / largeur, centre[1] / hauteur,
                     math.sqrt(aire / (largeur * hauteur)),
                     math.log(rh) * 2, math.log(rv) * 2])


def couverture(liste_coins, largeur, hauteur, n=(6, 4)):
    """Grille n[0] × n[1] de l'image : True où au moins un coin est tombé."""
    grille = np.zeros((n[1], n[0]), bool)
    for coins in liste_coins:
        i = np.clip((coins[:, 0] / largeur * n[0]).astype(int), 0, n[0] - 1)
        j = np.clip((coins[:, 1] / hauteur * n[1]).astype(int), 0, n[1] - 1)
        grille[j, i] = True
    return grille


def texte_couverture(grille):
    return "\n".join("    " + " ".join("■" if v else "·" for v in ligne) for ligne in grille)


# ----------------------------------------------------------- modèles optiques

def projeter(objp, rvec, tvec, K, D, modele):
    if modele == "equidistant":
        pts, _ = cv2.fisheye.projectPoints(objp.reshape(-1, 1, 3), rvec, tvec, K, D[:4])
    else:
        pts, _ = cv2.projectPoints(objp, rvec, tvec, K, D)
    return pts.reshape(-1, 2)


def normaliser(points_px, K, D, modele):
    """Pixels → coordonnées normalisées sans distorsion, par itérations poussées.
    Les 5 itérations par défaut d'OpenCV ne suffisent pas au bord d'un grand angle."""
    pts = np.asarray(points_px, np.float64).reshape(-1, 1, 2)
    if modele == "equidistant":
        try:
            sortie = cv2.fisheye.undistortPoints(pts, K, np.asarray(D)[:4], criteria=CRITERE_ITER)
        except (TypeError, cv2.error):
            sortie = cv2.fisheye.undistortPoints(pts, K, np.asarray(D)[:4])
    elif hasattr(cv2, "undistortPointsIter"):
        sortie = cv2.undistortPointsIter(pts, K, D, None, None, CRITERE_ITER)
    else:
        try:
            sortie = cv2.undistortPoints(pts, K, D, criteria=CRITERE_ITER)
        except (TypeError, cv2.error):
            sortie = cv2.undistortPoints(pts, K, D)
    return sortie.reshape(-1, 2)


def _calibrer_brut(objp, liste_coins, taille, modele):
    """Calibration d'un modèle. Renvoie K, D, rvecs, tvecs."""
    n = len(liste_coins)
    if modele == "equidistant":
        obj = [objp.reshape(-1, 1, 3)] * n
        img = [c.reshape(-1, 1, 2) for c in liste_coins]
        drapeaux = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
        _, K, D, rvecs, tvecs = cv2.fisheye.calibrate(
            obj, img, taille, np.eye(3), np.zeros((4, 1)), flags=drapeaux,
            criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 200, 1e-9))
        return K, D.ravel(), rvecs, tvecs
    obj = [objp.astype(np.float32)] * n
    img = [c.astype(np.float32) for c in liste_coins]
    drapeaux = cv2.CALIB_RATIONAL_MODEL if modele == "rational_polynomial" else 0
    _, K, D, rvecs, tvecs = cv2.calibrateCamera(
        obj, img, taille, None, None, flags=drapeaux,
        criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 200, 1e-9))
    return K, D.ravel(), rvecs, tvecs


def erreurs_par_vue(objp, liste_coins, K, D, rvecs, tvecs, modele):
    return np.array([
        math.sqrt(np.mean(np.sum((projeter(objp, r, t, K, D, modele) - c) ** 2, axis=1)))
        for c, r, t in zip(liste_coins, rvecs, tvecs)])


def erreur_rms(objp, liste_coins, K, D, rvecs, tvecs, modele):
    tout = np.concatenate([np.sum((projeter(objp, r, t, K, D, modele) - c) ** 2, axis=1)
                           for c, r, t in zip(liste_coins, rvecs, tvecs)])
    return math.sqrt(tout.mean())


def pose(objp, coins, K, D, modele, methode=cv2.SOLVEPNP_ITERATIVE):
    """Pose du damier (ou de l'ArUco) par PnP sur les points normalisés. Valable pour les
    trois modèles, sans dépendre de cv2.fisheye.solvePnP (absent d'OpenCV 4.6).
    Pour un ArUco : methode=cv2.SOLVEPNP_IPPE_SQUARE, coins dans l'ordre d'OpenCV."""
    norm = normaliser(coins, K, D, modele)
    ok, rvec, tvec = cv2.solvePnP(objp.astype(np.float64), norm, np.eye(3), None, flags=methode)
    return ok, rvec, tvec


def inclinaison_deg(objp, coins, K, D, modele):
    """Angle entre le plan du damier et le plan de l'image (0° = damier face à la caméra)."""
    ok, rvec, _ = pose(objp, coins, K, D, modele)
    if not ok:
        return float("nan")
    R = cv2.Rodrigues(rvec)[0]
    return math.degrees(math.acos(min(1.0, abs(R[2, 2]))))


def calibrer_modele(objp, liste_coins, taille, modele, seuil_rejet=3.0, vues_min=10):
    """Calibration avec rejet itératif des vues aberrantes (flou, coins mal détectés)."""
    garde = list(range(len(liste_coins)))
    rejetees = []
    for _ in range(4):
        coins = [liste_coins[i] for i in garde]
        K, D, rvecs, tvecs = _calibrer_brut(objp, coins, taille, modele)
        err = erreurs_par_vue(objp, coins, K, D, rvecs, tvecs, modele)
        limite = max(seuil_rejet * float(np.median(err)), 0.5)
        mauvaises = [garde[i] for i in np.where(err > limite)[0]]
        if not mauvaises or len(garde) - len(mauvaises) < vues_min:
            break
        rejetees += mauvaises
        garde = [i for i in garde if i not in mauvaises]
    coins = [liste_coins[i] for i in garde]
    return {
        "modele": modele, "K": K, "D": D, "garde": garde, "rejetees": sorted(rejetees),
        "rms": erreur_rms(objp, coins, K, D, rvecs, tvecs, modele),
        "erreurs_vues": err,
    }


def validation_croisee(objp, liste_coins, taille, modele, plis=5):
    """Erreur de reprojection (px RMS) sur des vues exclues de la calibration.

    L'erreur sur les vues d'apprentissage baisse toujours quand on ajoute des coefficients ;
    celle-ci départage honnêtement les modèles (le rationnel peut sur-apprendre)."""
    n = len(liste_coins)
    ordre = np.arange(n)
    carres = []
    for k in range(plis):
        test = ordre[k::plis]
        appr = [i for i in ordre if i not in set(test)]
        if len(appr) < 6 or len(test) == 0:
            continue
        K, D, _, _ = _calibrer_brut(objp, [liste_coins[i] for i in appr], taille, modele)
        for i in test:
            ok, r, t = pose(objp, liste_coins[i], K, D, modele)
            if ok:
                carres.append(np.sum((projeter(objp, r, t, K, D, modele) - liste_coins[i]) ** 2, axis=1))
    return math.sqrt(np.concatenate(carres).mean()) if carres else float("inf")


def champ_de_vue(K, D, modele, largeur, hauteur):
    """Champ horizontal et vertical en degrés, mesurés au milieu des bords de l'image."""
    bords = np.array([[0, hauteur / 2], [largeur - 1, hauteur / 2],
                      [largeur / 2, 0], [largeur / 2, hauteur - 1]], np.float64)
    n = normaliser(bords, K, D, modele)
    angle = lambda v: math.degrees(math.atan(abs(v)))
    return angle(n[0, 0]) + angle(n[1, 0]), angle(n[2, 1]) + angle(n[3, 1])


# ----------------------------------------------------------------- fichier

def _liste(v):
    return "[" + ", ".join(f"{float(x):.10g}" for x in np.ravel(v)) + "]"


def ecrire_yaml(chemin, res, largeur, hauteur, extra):
    """Format camera_info de ROS (camera_calibration_parsers), lu par Intrinseques.depuis_yaml.
    Le bloc `droneload` en plus est ignoré par ROS et sert de trace."""
    K, D = res["K"], np.ravel(res["D"])
    if res["modele"] == "equidistant":
        D = D[:4]
    P = np.hstack([K, np.zeros((3, 1))])
    lignes = [
        "# Calibration intrinsèque IMX708 grand angle, générée par calibrer_camera.",
        "# Ne vaut que pour la résolution, le mode capteur et la mise au point notés plus bas.",
        f"image_width: {largeur}",
        f"image_height: {hauteur}",
        "camera_name: imx708_wide",
        "camera_matrix:",
        "  rows: 3", "  cols: 3", f"  data: {_liste(K)}",
        f"distortion_model: {res['modele']}",
        "distortion_coefficients:",
        "  rows: 1", f"  cols: {len(D)}", f"  data: {_liste(D)}",
        "rectification_matrix:",
        "  rows: 3", "  cols: 3", f"  data: {_liste(np.eye(3))}",
        "projection_matrix:",
        "  rows: 3", "  cols: 4", f"  data: {_liste(P)}",
        "droneload:",
    ]
    for cle, val in extra.items():
        lignes.append(f"  {cle}: {json.dumps(val, ensure_ascii=False)}")
    pathlib.Path(chemin).write_text("\n".join(lignes) + "\n", encoding="utf-8")


def lire_yaml(chemin):
    import yaml
    with open(chemin, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    K = np.array(d["camera_matrix"]["data"], np.float64).reshape(3, 3)
    D = np.array(d["distortion_coefficients"]["data"], np.float64)
    return d, K, D, d.get("distortion_model", "plumb_bob")


# --------------------------------------------------------------- commandes

def cmd_capturer(a):
    dossier = pathlib.Path(a.dossier).expanduser()
    dossier.mkdir(parents=True, exist_ok=True)
    motif = (a.colonnes, a.lignes)
    images, info = ouvrir_camera(a.source, a.largeur, a.hauteur, a.cadence,
                                 None if a.mode_capteur_natif else TAILLE_CAPTEUR,
                                 a.position_lentille, a.indice)
    info.update(largeur=a.largeur, hauteur=a.hauteur, date=datetime.datetime.now().isoformat(timespec="seconds"))
    (dossier / "capture.json").write_text(json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"Capture : {info}")
    if info.get("scaler_crop") and info["scaler_crop"][2] < 4000:
        print("ATTENTION : ScalerCrop recadré, le champ n'est pas complet.")

    # Focale nominale de la fiche, pour estimer l'inclinaison du damier pendant la capture.
    K_fiche = np.array([[FOCALE_FICHE_PX * a.largeur, 0, a.largeur / 2],
                        [0, FOCALE_FICHE_PX * a.largeur, a.hauteur / 2], [0, 0, 1]])
    objp = points_damier(a.colonnes, a.lignes, a.cote)
    incline = lambda c: inclinaison_deg(objp, c, K_fiche, np.zeros(5), "plumb_bob") >= INCLINAISON_MIN_DEG
    existantes = sorted(dossier.glob("vue_*.png"))
    descripteurs, tous_coins = [], []
    for f in existantes:                                   # reprise d'une capture interrompue
        c = detecter_damier(cv2.imread(str(f), cv2.IMREAD_GRAYSCALE), motif)
        if c is not None:
            descripteurs.append(descripteur_vue(c, motif, a.largeur, a.hauteur))
            tous_coins.append(c)
    n = len(existantes)
    n_inclinees = sum(incline(c) for c in tous_coins)
    affichage = a.apercu and (os.environ.get("DISPLAY") or sys.platform == "win32")
    precedents, t_message = None, 0.0
    t_vu = t_autres = time.monotonic()
    t_apercu = 0.0
    print(f"{n} vues déjà présentes. Objectif : {a.nombre}. Ctrl+C pour arrêter.")
    try:
        for image in images:
            gris = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            # Recherche à demi-résolution (≈ 40 ms), puis coins précis en pleine résolution.
            # Pas de CALIB_CB_FAST_CHECK : il rejetait des damiers bien visibles à 1 m.
            petit = cv2.resize(gris, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            vu = vu_rapide(petit, motif)
            coins = detecter_damier(gris, motif) if vu else None
            etat = "damier non vu"
            if coins is None:
                if time.monotonic() - t_vu > 3.0 and time.monotonic() - t_autres > 3.0:
                    t_autres = time.monotonic()
                    for autre in motifs_voisins(motif):
                        if vu_rapide(petit, autre):
                            print(f"\n  Un damier de {autre[0]}×{autre[1]} coins intérieurs est visible : "
                                  f"relancer avec --colonnes {autre[0]} --lignes {autre[1]}.")
                            break
            else:
                t_vu = time.monotonic()
            if time.monotonic() - t_apercu > 2.0:
                t_apercu = time.monotonic()
                cv2.imwrite(str(dossier / "apercu.jpg"), petit)
            if coins is not None:
                immobile = (precedents is not None
                            and np.max(np.linalg.norm(coins - precedents, axis=1)) < a.seuil_immobile)
                desc = descripteur_vue(coins, motif, a.largeur, a.hauteur)
                nouveaute = (min(np.linalg.norm(desc - d) for d in descripteurs)
                             if descripteurs else 1.0)
                if not immobile:
                    etat = "damier vu, tenir immobile"
                elif nouveaute < a.seuil_nouveaute:
                    etat = "position déjà enregistrée : déplacer, incliner ou approcher le damier"
                else:
                    nom = dossier / f"vue_{n:03d}.png"
                    cv2.imwrite(str(nom), image)
                    descripteurs.append(desc)
                    tous_coins.append(coins)
                    n += 1
                    n_inclinees += incline(coins)
                    grille = couverture(tous_coins, a.largeur, a.hauteur)
                    print(f"\n[{n}/{a.nombre}] {nom.name} enregistrée, dont {n_inclinees}/{a.inclinees} "
                          f"inclinées de plus de {INCLINAISON_MIN_DEG:.0f}°. Couverture de l'image "
                          f"{grille.mean() * 100:.0f} % :\n{texte_couverture(grille)}")
                    if n_inclinees < a.inclinees and n >= a.nombre // 2:
                        print("  Il manque des vues inclinées : pencher le damier de 20 à 45° vers "
                              "la gauche, la droite, le haut, le bas. Un damier posé à plat ne suffit pas.")
                    if n >= a.nombre and n_inclinees >= a.inclinees:
                        break
                precedents = coins
            else:
                precedents = None
            if time.monotonic() - t_message > 1.0:
                print(f"\r  {etat:<75}", end="", flush=True)
                t_message = time.monotonic()
            if affichage:
                vue = image.copy()
                if coins is not None:
                    cv2.drawChessboardCorners(vue, motif, coins.astype(np.float32).reshape(-1, 1, 2), True)
                for c in tous_coins:
                    for p in c[::6]:
                        cv2.circle(vue, (int(p[0]), int(p[1])), 2, (0, 255, 255), -1)
                cv2.putText(vue, f"{n}/{a.nombre} {etat}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                cv2.imshow("calibration", vue)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    print(f"\n{n} vues dans {dossier}. Étape suivante : calibrer_camera calibrer --dossier {dossier}")


def cmd_calibrer(a):
    dossier = pathlib.Path(a.dossier).expanduser()
    motif = (a.colonnes, a.lignes)
    objp = points_damier(a.colonnes, a.lignes, a.cote)
    fichiers = sorted(f for f in glob.glob(str(dossier / "*.png")) + glob.glob(str(dossier / "*.jpg"))
                      if not os.path.basename(f).startswith(("apercu", "calibration")))
    if not fichiers:
        sys.exit(f"Aucune image dans {dossier}")
    noms, liste_coins, taille = [], [], None
    for f in fichiers:
        gris = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if taille is None:
            taille = (gris.shape[1], gris.shape[0])
        elif (gris.shape[1], gris.shape[0]) != taille:
            sys.exit(f"{f} : taille {gris.shape[1]}×{gris.shape[0]} différente de {taille}")
        c = detecter_damier(gris, motif)
        if c is not None:
            noms.append(os.path.basename(f))
            liste_coins.append(c)
    print(f"Damier {a.colonnes}×{a.lignes} coins, cases de {a.cote * 1000:.0f} mm : "
          f"trouvé dans {len(liste_coins)} images sur {len(fichiers)}.")
    if len(liste_coins) < 10:
        autre = (a.colonnes - 1, a.lignes - 1)
        essai = sum(detecter_damier(cv2.imread(f, cv2.IMREAD_GRAYSCALE), autre) is not None
                    for f in fichiers[:5])
        if essai:
            print(f"Le damier est trouvé avec {autre[0]}×{autre[1]} : relancer avec "
                  f"--colonnes {autre[0]} --lignes {autre[1]} (on compte les coins intérieurs, "
                  "pas les cases).")
        sys.exit("Moins de 10 vues exploitables : refaire la capture.")

    largeur, hauteur = taille
    grille = couverture(liste_coins, largeur, hauteur)
    print(f"Couverture de l'image : {grille.mean() * 100:.0f} %\n{texte_couverture(grille)}")
    if not (grille[0, 0] and grille[0, -1] and grille[-1, 0] and grille[-1, -1]):
        print("ATTENTION : un coin de l'image n'a aucun point. La distorsion y sera extrapolée, "
              "or c'est là que la recherche voit les ArUco en premier.")

    modeles = MODELES if a.modele == "auto" else (a.modele,)
    resultats = []
    for m in modeles:
        try:
            r = calibrer_modele(objp, liste_coins, taille, m)
            gardes = [liste_coins[i] for i in r["garde"]]
            r["cv"] = validation_croisee(objp, gardes, taille, m)
            r["fov"] = champ_de_vue(r["K"], r["D"], m, largeur, hauteur)
            resultats.append(r)
        except cv2.error as e:
            print(f"{m} : échec de la calibration ({str(e).splitlines()[-1]})")
    if not resultats:
        sys.exit("Aucun modèle n'a convergé.")

    print("\n| Modèle | Vues gardées | RMS (px) | Validation croisée (px) | fx | Champ H × V |")
    print("|---|---|---|---|---|---|")
    for r in resultats:
        print(f"| {r['modele']} | {len(r['garde'])}/{len(liste_coins)} | {r['rms']:.3f} | "
              f"{r['cv']:.3f} | {r['K'][0, 0]:.1f} | {r['fov'][0]:.1f}° × {r['fov'][1]:.1f}° |")

    # Le plus simple l'emporte s'il reste à 5 % du meilleur : moins de risque d'extrapolation.
    meilleur_cv = min(r["cv"] for r in resultats)
    ordre_simplicite = {"plumb_bob": 0, "equidistant": 1, "rational_polynomial": 2}
    choix = min((r for r in resultats if r["cv"] <= 1.05 * meilleur_cv),
                key=lambda r: ordre_simplicite[r["modele"]])
    print(f"\nModèle retenu : {choix['modele']} (validation croisée {choix['cv']:.3f} px).")
    for i in choix["rejetees"]:
        print(f"  vue rejetée (aberrante) : {noms[i]}")

    capture = {}
    if (dossier / "capture.json").exists():
        capture = json.loads((dossier / "capture.json").read_text(encoding="utf-8"))
    extra = {
        "date": datetime.date.today().isoformat(),
        "damier": f"{a.colonnes}x{a.lignes} coins, {a.cote * 1000:.1f} mm",
        "vues": len(choix["garde"]),
        "rms_px": round(choix["rms"], 4),
        "validation_croisee_px": round(choix["cv"], 4),
        "champ_deg": [round(v, 2) for v in choix["fov"]],
        "comparaison": {r["modele"]: round(r["cv"], 4) for r in resultats},
        "capture": capture,
    }
    # Contrôles de conditionnement : l'erreur de reprojection ne les voit pas. Avec des vues
    # toutes face à la caméra, focale et distance se compensent : l'erreur reste faible et la
    # focale peut être fausse de 20 % ou plus.
    gardes = [liste_coins[i] for i in choix["garde"]]
    inclinaisons = np.array([inclinaison_deg(objp, c, choix["K"], choix["D"], choix["modele"])
                             for c in gardes])
    n_incl = int(np.sum(inclinaisons >= INCLINAISON_MIN_DEG))
    fx_fiche = FOCALE_FICHE_PX * largeur
    ecart_fx = choix["K"][0, 0] / fx_fiche - 1
    print(f"Vues inclinées de plus de {INCLINAISON_MIN_DEG:.0f}° : {n_incl}/{len(gardes)} "
          f"(inclinaison max {np.nanmax(inclinaisons):.0f}°).")
    print(f"fx = {choix['K'][0, 0]:.1f} px, fiche ≈ {fx_fiche:.0f} px en plein champ ({ecart_fx * 100:+.0f} %).")
    problemes = []
    if n_incl < 5:
        problemes.append(f"seulement {n_incl} vues inclinées de plus de {INCLINAISON_MIN_DEG:.0f}° : la focale "
                         "n'est pas déterminée. Recapturer en penchant le damier de 20 à 45°.")
    if abs(ecart_fx) > 0.10:
        problemes.append(f"fx s'écarte de {ecart_fx * 100:+.0f} % de la fiche : mode capteur recadré, "
                         "vues mal conditionnées ou mauvais nombre de coins.")
    extra["vues_inclinees"] = n_incl
    extra["ecart_fx_fiche"] = round(ecart_fx, 4)
    for pb in problemes:
        print("ERREUR : " + pb)
    if problemes and not a.forcer:
        sys.exit("Calibration NON écrite. Corriger la capture, ou relancer avec --forcer pour l'écrire quand même.")

    sortie = pathlib.Path(a.sortie).expanduser() if a.sortie else dossier / "calibration.yaml"
    ecrire_yaml(sortie, choix, largeur, hauteur, extra)
    print(f"Écrit : {sortie}")

    # Image de contrôle : la plus excentrée, redressée. Les lignes du damier doivent être droites.
    i_bord = max(choix["garde"], key=lambda i: np.linalg.norm(liste_coins[i].mean(0) - [largeur / 2, hauteur / 2]))
    img = cv2.imread(str(dossier / noms[i_bord]))
    K, D = choix["K"], choix["D"]
    if choix["modele"] == "equidistant":
        nK = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(K, D[:4], taille, np.eye(3), balance=0.5)
        redressee = cv2.fisheye.undistortImage(img, K, D[:4], Knew=nK)
    else:
        nK, _ = cv2.getOptimalNewCameraMatrix(K, D, taille, 0.5)
        redressee = cv2.undistort(img, K, D, None, nK)
    controle = sortie.with_name(sortie.stem + "_controle.jpg")
    cv2.imwrite(str(controle), np.hstack([img, redressee]))
    print(f"Contrôle visuel (gauche brute, droite redressée) : {controle}")

    if choix["cv"] > 0.5:
        print("ATTENTION : erreur de validation > 0,5 px. Vérifier le flou, la planéité du damier "
              "et la mise au point, puis recapturer.")


def cmd_verifier(a):
    d, K, D, modele = lire_yaml(pathlib.Path(a.calibration).expanduser())
    capture = (d.get("droneload") or {}).get("capture") or {}
    taille_capteur = capture.get("mode_capteur") or TAILLE_CAPTEUR
    sources = ([cv2.imread(f) for f in a.images] if a.images else
               ouvrir_camera(a.source, d["image_width"], d["image_height"], 15.0, taille_capteur,
                             capture.get("position_lentille", POSITION_LENTILLE), a.indice)[0])
    motif = (a.colonnes, a.lignes)
    objp = points_damier(a.colonnes, a.lignes, a.cote)
    if a.aruco:
        dico = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, a.dictionnaire))
        s = a.aruco / 2
        obj_aruco = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)
        if hasattr(cv2.aruco, "ArucoDetector"):
            det = cv2.aruco.ArucoDetector(dico, cv2.aruco.DetectorParameters())
            detecter = det.detectMarkers
        else:
            params = cv2.aruco.DetectorParameters_create()
            detecter = lambda g: cv2.aruco.detectMarkers(g, dico, parameters=params)
    print("Distances mesurées depuis le centre optique. Ctrl+C pour arrêter.")
    try:
        for image in sources:
            gris = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            mesures = []
            if a.aruco:
                coins, ids, _ = detecter(gris)
                for c, i in zip(coins or [], [] if ids is None else ids.ravel()):
                    ok, r, t = pose(obj_aruco, c.reshape(-1, 2), K, D, modele, cv2.SOLVEPNP_IPPE_SQUARE)
                    if ok:
                        mesures.append((f"ArUco {i}", t.ravel()))
            else:
                c = detecter_damier(gris, motif)
                if c is not None:
                    ok, r, t = pose(objp, c, K, D, modele)
                    if ok:
                        centre = cv2.Rodrigues(r)[0] @ objp.mean(0) + t.ravel()
                        mesures.append(("damier (centre)", centre))
            for nom, p in mesures:
                angle = math.degrees(math.atan2(math.hypot(p[0], p[1]), p[2]))
                print(f"{nom} : distance {np.linalg.norm(p):.3f} m, profondeur {p[2]:.3f} m, "
                      f"à {angle:.1f}° de l'axe optique")
            if a.images:
                continue
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sous = p.add_subparsers(dest="commande", required=True)

    def damier(sp):
        sp.add_argument("--colonnes", type=int, default=9, help="coins intérieurs par ligne (défaut 9)")
        sp.add_argument("--lignes", type=int, default=6, help="coins intérieurs par colonne (défaut 6)")
        sp.add_argument("--cote", type=float, default=0.034, help="côté d'une case en m (défaut 0,034)")

    def camera(sp):
        sp.add_argument("--source", choices=["picamera2", "v4l2"], default="picamera2")
        sp.add_argument("--indice", type=int, default=0, help="numéro de la caméra v4l2")

    c = sous.add_parser("capturer", help="enregistrer des vues du damier")
    damier(c)
    camera(c)
    c.add_argument("--dossier", required=True)
    c.add_argument("--nombre", type=int, default=40)
    c.add_argument("--inclinees", type=int, default=15,
                   help="vues inclinées de plus de 20° exigées avant l'arrêt (défaut 15)")
    c.add_argument("--largeur", type=int, default=LARGEUR)
    c.add_argument("--hauteur", type=int, default=HAUTEUR)
    c.add_argument("--cadence", type=float, default=15.0)
    c.add_argument("--position-lentille", type=float, default=POSITION_LENTILLE)
    c.add_argument("--mode-capteur-natif", action="store_true",
                   help="laisser libcamera choisir le mode (recadré en 1536×864 sur l'IMX708)")
    c.add_argument("--seuil-immobile", type=float, default=1.5, help="px entre deux images")
    c.add_argument("--seuil-nouveaute", type=float, default=0.12)
    c.add_argument("--apercu", action="store_true", help="fenêtre d'aperçu (écran ou ssh -X)")
    c.set_defaults(f=cmd_capturer)

    c = sous.add_parser("calibrer", help="calculer la calibration à partir des vues")
    damier(c)
    c.add_argument("--dossier", required=True)
    c.add_argument("--modele", choices=("auto",) + MODELES, default="auto")
    c.add_argument("--sortie", help="fichier YAML (défaut : DOSSIER/calibration.yaml)")
    c.add_argument("--forcer", action="store_true", help="écrire même si les contrôles échouent")
    c.set_defaults(f=cmd_calibrer)

    c = sous.add_parser("verifier", help="mesurer une distance avec la calibration")
    damier(c)
    camera(c)
    c.add_argument("--calibration", required=True)
    c.add_argument("--aruco", type=float, help="côté de l'ArUco en m ; sans cette option, mesure le damier")
    c.add_argument("--dictionnaire", default="DICT_4X4_50")
    c.add_argument("images", nargs="*", help="images à analyser au lieu de la caméra")
    c.set_defaults(f=cmd_verifier)

    a = p.parse_args(argv)
    a.f(a)


if __name__ == "__main__":
    main()
