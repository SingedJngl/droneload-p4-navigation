#!/usr/bin/env python3
"""Vision ArUco de test sur le Pi 5, avec la calibration au damier.

Reprend le programme de test d'Alvaro (deux flux Picamera2, détection sur le flux réduit,
affinage des coins en pleine résolution, distance par PnP sur la taille du marqueur), avec
trois corrections :
  - focale, centre optique et distorsion lus dans calibration.yaml (calibrer_camera.py),
    au lieu d'une focale codée en dur et d'une image supposée sans distorsion ;
  - mise au point fixe, à la même position que pendant la calibration (l'autofocus continu
    déplace la focale) ;
  - mode capteur plein champ 2304 × 1296 imposé, comme pendant la calibration.

    python3 vision_aruco.py --calibration ~/calib_imx708/calibration.yaml --taille 0.20
    python3 vision_aruco.py --calibration ... --taille 0.228                 # ArUco de test
    python3 vision_aruco.py --calibration ... --taille 0.20 --sans-ecran     # en SSH
"""

import argparse
import math
import time

import cv2
import numpy as np

from calibrer_camera import TAILLE_CAPTEUR, lire_yaml, normaliser, pose

LARGEUR, HAUTEUR = 2304, 1296          # flux principal : affinage des coins et PnP
LORES_L, LORES_H = 1536, 864           # flux réduit : détection et affichage
ECHELLE = LARGEUR / LORES_L


def creer_detecteur(dico):
    """Détecteur ArUco pour OpenCV 4.6 (apt d'Ubuntu 24.04) comme pour 4.7 et plus.

    Raison : sous 4.6, ArucoDetector n'existe pas, et régler un champ d'un
    DetectorParameters() construit directement plante le programme (erreur de segmentation).
    """
    recent = hasattr(cv2.aruco, "ArucoDetector")          # OpenCV ≥ 4.7
    params = cv2.aruco.DetectorParameters() if recent else cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
    params.adaptiveThreshWinSizeMin, params.adaptiveThreshWinSizeMax = 3, 33
    params.adaptiveThreshWinSizeStep = 10
    params.minMarkerPerimeterRate = 0.015
    if recent:
        return cv2.aruco.ArucoDetector(dico, params).detectMarkers
    return lambda image: cv2.aruco.detectMarkers(image, dico, parameters=params)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--calibration", required=True, help="calibration.yaml de calibrer_camera.py")
    p.add_argument("--taille", type=float, required=True,
                   help="côté du carré NOIR de l'ArUco en m, mesuré à la règle sur l'impression")
    p.add_argument("--dictionnaire", default="DICT_4X4_50")
    p.add_argument("--exposition-us", type=int, default=10000,
                   help="0 = automatique. 10 ms couvre une période du scintillement à 100 Hz (mesure du 10/12)")
    p.add_argument("--cadence", type=float, default=30.0)
    p.add_argument("--sans-ecran", action="store_true")
    p.add_argument("--toutes", type=int, default=10, help="afficher 1 mesure sur N dans le terminal")
    a = p.parse_args()

    donnees, K, D, modele = lire_yaml(a.calibration)
    capture = (donnees.get("droneload") or {}).get("capture") or {}
    l0, h0 = donnees["image_width"], donnees["image_height"]
    if abs(LARGEUR / l0 - HAUTEUR / h0) > 1e-3:
        raise SystemExit(f"Calibration en {l0}×{h0} : format différent de {LARGEUR}×{HAUTEUR}.")
    s = LARGEUR / l0                         # même champ, autre résolution : K suit l'échelle
    K = K.copy()
    K[:2, :] *= s
    mode = tuple(capture.get("mode_capteur") or TAILLE_CAPTEUR)
    lentille = capture.get("position_lentille")
    print(f"Calibration {modele}, fx = {K[0, 0]:.1f} px à {LARGEUR} px, mode capteur {mode}, "
          f"lentille {lentille}")

    from picamera2 import Picamera2
    from libcamera import controls
    cam = Picamera2()
    config = cam.create_video_configuration(
        main={"size": (LARGEUR, HAUTEUR), "format": "YUV420"},
        lores={"size": (LORES_L, LORES_H), "format": "YUV420"},
        raw={"size": mode},
        controls={"FrameRate": a.cadence}, buffer_count=4)
    cam.configure(config)
    ctrl = {"Sharpness": 1.5}
    if "LensPosition" in cam.camera_controls and lentille is not None:
        ctrl.update(AfMode=controls.AfModeEnum.Manual, LensPosition=float(lentille))
    if a.exposition_us:
        ctrl["ExposureTime"] = a.exposition_us
        if "ExposureTimeMode" in cam.camera_controls:
            # libcamera 0.5 et plus ignore ExposureTime tant que ExposureTimeMode reste en automatique.
            enum_expo = getattr(controls, "ExposureTimeModeEnum", None)
            ctrl["ExposureTimeMode"] = getattr(enum_expo, "Manual", 1)
    cam.set_controls(ctrl)
    cam.start()
    time.sleep(0.5)
    meta = cam.capture_metadata()
    print("Mode capteur utilisé :", cam.camera_configuration()["raw"]["size"],
          "ScalerCrop :", meta.get("ScalerCrop"),
          "ExposureTime :", meta.get("ExposureTime"), "µs, AnalogueGain :", meta.get("AnalogueGain"))

    dico = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, a.dictionnaire))
    detecter = creer_detecteur(dico)
    fen = max(3, int(round(3 * ECHELLE)))
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
    d = a.taille / 2
    obj = np.array([[-d, d, 0], [d, d, 0], [d, -d, 0], [-d, -d, 0]], np.float64)
    police, jaune = cv2.FONT_HERSHEY_SIMPLEX, (0, 255, 255)
    n, t_prec, ips = 0, time.time(), 0.0

    try:
        while True:
            req = cam.capture_request()
            gris = req.make_array("main")[:HAUTEUR, :LARGEUR]
            gris_lo = req.make_array("lores")[:LORES_H, :LORES_L]
            req.release()
            coins, ids, _ = detecter(gris_lo)
            ecran = None if a.sans_ecran else cv2.cvtColor(gris_lo, cv2.COLOR_GRAY2BGR)
            if ids is not None:
                if ecran is not None:
                    cv2.aruco.drawDetectedMarkers(ecran, coins, ids)
                for c, i in zip(coins, ids.ravel()):
                    pts = (c[0] * ECHELLE).astype(np.float32).reshape(-1, 1, 2)
                    cv2.cornerSubPix(gris, pts, (fen, fen), (-1, -1), crit)
                    pts = pts.reshape(-1, 2).astype(np.float64)
                    ok, rvec, tvec = pose(obj, pts, K, D, modele, cv2.SOLVEPNP_IPPE_SQUARE)
                    if not ok:
                        continue
                    x, y, z = tvec.ravel()
                    dist = float(np.linalg.norm(tvec))
                    xn, yn = normaliser(pts.mean(0), K, D, modele)[0]
                    angle = math.degrees(math.atan(math.hypot(xn, yn)))
                    if n % a.toutes == 0:
                        print(f"ID {i} : X={x * 100:.1f} Y={y * 100:.1f} Z={z * 100:.1f} cm  "
                              f"distance={dist * 100:.1f} cm  à {angle:.1f}° de l'axe  ({ips:.0f} i/s)")
                    if ecran is not None:
                        u, v = (pts.mean(0) / ECHELLE).astype(int)
                        cv2.putText(ecran, f"ID {i} {dist * 100:.1f} cm", (u + 10, v), police, 0.8, jaune, 2)
            t = time.time()
            ips = 0.9 * ips + 0.1 / max(t - t_prec, 1e-6)
            t_prec, n = t, n + 1
            if ecran is not None:
                cv2.drawMarker(ecran, (LORES_L // 2, LORES_H // 2), (0, 255, 0), cv2.MARKER_CROSS, 30, 2)
                cv2.imshow("Vision ArUco", ecran)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()
        if not a.sans_ecran:      # sans écran, OpenCV « headless » lève une erreur ici
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
