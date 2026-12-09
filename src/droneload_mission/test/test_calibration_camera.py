"""Calibration sur des images synthétiques : un damier 9 × 6 coins, cases de 35 mm, vu par une
caméra grand angle de modèle connu. Focale de l'IMX708 Wide (2,75 mm, pixels de 1,4 µm, binning
2 × 2 puis mise à l'échelle 1536 px : 655 px) et distorsion réglée pour donner ses 102° de champ
horizontal, écrite en modèle équidistant.
Vérifie que la focale, le centre et le champ sont retrouvés, et que le fichier écrit est
relu par Intrinseques.depuis_yaml du nœud /vision."""

import math

import cv2
import numpy as np
import pytest
import yaml

from droneload_mission import calibration_camera as cc
from droneload_mission.detection import Intrinseques

L, H = 1536, 864
K_VRAI = np.array([[655.0, 0, 773.0], [0, 655.0, 428.0], [0, 0, 1]])
D_VRAI = np.array([0.33, 0.09, 0.0, 0.0])          # équidistant, proche d'un sténopé + barillet
COLS, LIGS, COTE = 9, 6, 0.035


def texture_damier(px_par_m=2000):
    """Damier de (COLS+1) × (LIGS+1) cases, marge blanche d'une case. Origine : premier coin
    intérieur, comme cc.points_damier."""
    cases = (COLS + 1, LIGS + 1)
    marge = COTE
    lx, ly = cases[0] * COTE + 2 * marge, cases[1] * COTE + 2 * marge
    w, h = int(lx * px_par_m), int(ly * px_par_m)
    xs = (np.arange(w) + 0.5) / px_par_m - marge
    ys = (np.arange(h) + 0.5) / px_par_m - marge
    ix = np.floor(xs / COTE).astype(int)
    iy = np.floor(ys / COTE).astype(int)
    tex = np.where((ix[None, :] + iy[:, None]) % 2 == 0, 30, 225).astype(np.uint8)
    dedans = ((xs >= 0) & (xs < cases[0] * COTE))[None, :] & ((ys >= 0) & (ys < cases[1] * COTE))[:, None]
    tex[~dedans] = 255
    # Origine de la texture : coin (−COTE − marge) ; le premier coin intérieur est à (COTE, COTE).
    return tex, px_par_m, marge + COTE


RAYONS = None


def rendre(rvec, tvec, tex, ppm, decalage):
    global RAYONS
    if RAYONS is None:
        u, v = np.meshgrid(np.arange(L, dtype=np.float64), np.arange(H, dtype=np.float64))
        pix = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
        n = cv2.fisheye.undistortPoints(pix, K_VRAI, D_VRAI).reshape(-1, 2)
        RAYONS = np.hstack([n, np.ones((len(n), 1))])
    R = cv2.Rodrigues(rvec)[0]
    t = np.asarray(tvec, np.float64).ravel()
    # Point du plan du damier : X = R⁻¹ (λ r − t), avec X_z = 0.
    Rt = R.T
    a = RAYONS @ Rt[2]
    lam = (Rt[2] @ t) / a
    X = (lam[:, None] * RAYONS - t) @ Rt.T
    mx = ((X[:, 0] + decalage) * ppm).reshape(H, L).astype(np.float32)
    my = ((X[:, 1] + decalage) * ppm).reshape(H, L).astype(np.float32)
    mx[(lam <= 0).reshape(H, L)] = -1
    img = cv2.remap(tex, mx, my, cv2.INTER_AREA if False else cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT, borderValue=150)
    bruit = np.random.default_rng(int(abs(t[0]) * 1e4)).normal(0, 2.0, img.shape)
    return np.clip(img + bruit, 0, 255).astype(np.uint8)


def poses():
    """Damier entre 0,45 et 0,9 m, réparti sur toute l'image, incliné jusqu'à 35°."""
    centre_damier = np.array([(COLS - 1) * COTE / 2, (LIGS - 1) * COTE / 2, 0])
    sortie = []
    rng = np.random.default_rng(3)
    for ax in (-38, -20, 0, 20, 38):              # direction du centre du damier, en degrés
        for ay in (-20, 0, 20):
            if len(sortie) >= 15:
                break
            z = rng.uniform(0.45, 0.9)
            direction = np.array([math.tan(math.radians(ax)), math.tan(math.radians(ay)), 1.0])
            direction /= np.linalg.norm(direction)
            rot = np.radians(rng.uniform(-30, 30, 3)) * np.array([1, 1, 0.5])
            R = cv2.Rodrigues(rot)[0]
            t = direction * z - R @ centre_damier
            sortie.append((rot, t))
    return sortie


@pytest.fixture(scope="module")
def dossier(tmp_path_factory):
    d = tmp_path_factory.mktemp("calib")
    tex, ppm, dec = texture_damier()
    for i, (r, t) in enumerate(poses()):
        cv2.imwrite(str(d / f"vue_{i:03d}.png"), rendre(r, t, tex, ppm, dec))
    return d


def test_detection(dossier):
    motif = (COLS, LIGS)
    vus = [cc.detecter_damier(cv2.imread(str(f), 0), motif) is not None
           for f in sorted(dossier.glob("*.png"))]
    assert sum(vus) >= 12


def test_calibration_retrouve_le_modele(dossier, capsys):
    sortie = dossier / "calibration.yaml"
    cc.main(["calibrer", "--dossier", str(dossier), "--sortie", str(sortie), "--cote", str(COTE)])
    texte = capsys.readouterr().out
    print(texte)
    donnees = yaml.safe_load(sortie.read_text(encoding="utf-8"))
    assert donnees["droneload"]["validation_croisee_px"] < 0.3
    assert donnees["distortion_model"] in ("equidistant", "rational_polynomial")

    intr = Intrinseques.depuis_yaml(donnees)
    assert (intr.largeur, intr.hauteur) == (L, H)
    assert abs(intr.K[0, 0] - K_VRAI[0, 0]) / K_VRAI[0, 0] < 0.01
    assert abs(intr.K[0, 2] - K_VRAI[0, 2]) < 3 and abs(intr.K[1, 2] - K_VRAI[1, 2]) < 3

    # Direction d'un point au bord, vue par le nœud /vision : moins de 0,3° d'erreur.
    bords = np.array([[40.0, 430.0], [1500.0, 100.0], [768.0, 840.0]])
    vrai = cv2.fisheye.undistortPoints(bords.reshape(-1, 1, 2), K_VRAI, D_VRAI).reshape(-1, 2)
    estime = intr.normaliser(bords)
    for a, b in zip(vrai, estime):
        ecart = math.degrees(math.acos(np.dot(np.append(a, 1), np.append(b, 1))
                                       / np.linalg.norm(np.append(a, 1)) / np.linalg.norm(np.append(b, 1))))
        assert ecart < 0.3


def test_champ_imx708(dossier):
    """Le champ horizontal retrouvé doit être celui de la fiche (102°), à 1° près."""
    _, K, D, modele = cc.lire_yaml(dossier / "calibration.yaml")
    h, v = cc.champ_de_vue(K, D, modele, L, H)
    assert abs(h - 102.0) < 1.0


def test_verifier_distance(dossier, capsys):
    """La distance au damier mesurée avec la calibration doit valoir la vraie à 1 % près."""
    sortie = dossier / "calibration.yaml"
    if not sortie.exists():
        cc.main(["calibrer", "--dossier", str(dossier), "--sortie", str(sortie), "--cote", str(COTE)])
    r, t = poses()[7]
    centre = cv2.Rodrigues(r)[0] @ np.array([(COLS - 1) * COTE / 2, (LIGS - 1) * COTE / 2, 0]) + t
    capsys.readouterr()
    cc.main(["verifier", "--calibration", str(sortie), "--cote", str(COTE), str(dossier / "vue_007.png")])
    texte = capsys.readouterr().out
    mesure = float(texte.split("distance ")[1].split(" m")[0])
    assert abs(mesure - np.linalg.norm(centre)) < 0.01 * np.linalg.norm(centre)


def test_capture_damier_sous_la_camera_a_1m(tmp_path, monkeypatch):
    """Régression du 09/12 : damier à plat sous la caméra à 1 m, « damier non vu » sur le Pi.
    La capture doit enregistrer chaque position tenue immobile."""
    tex, ppm, dec = texture_damier()
    centre = np.array([(COLS - 1) * COTE / 2, (LIGS - 1) * COTE / 2, 0])
    images = []
    for decalage in ((0.0, 0.0), (0.35, 0.0), (-0.35, 0.15)):
        r = np.array([0.05, 0.03, 0.2])
        t = np.array([decalage[0], decalage[1], 1.0]) - cv2.Rodrigues(r)[0] @ centre
        img = cv2.cvtColor(rendre(r, t, tex, ppm, dec), cv2.COLOR_GRAY2BGR)
        images += [img, img]                         # deux images identiques = damier immobile
    monkeypatch.setattr(cc, "ouvrir_camera", lambda *a, **k: (iter(images), {"source": "test"}))
    cc.main(["capturer", "--dossier", str(tmp_path), "--nombre", "3", "--cote", str(COTE)])
    assert len(list(tmp_path.glob("vue_*.png"))) == 3
    assert (tmp_path / "apercu.jpg").exists()


def test_damier_a_plat_refuse(tmp_path):
    """Régression du 09/12 : damier posé à plat sous la caméra, jamais incliné. La focale n'est
    alors pas déterminée (erreur de reprojection faible, fx fausse) : la calibration doit être
    refusée au lieu d'écrire un fichier faux."""
    tex, ppm, dec = texture_damier()
    centre = np.array([(COLS - 1) * COTE / 2, (LIGS - 1) * COTE / 2, 0])
    rng = np.random.default_rng(1)
    i = 0
    for x in (-0.45, -0.2, 0.0, 0.2, 0.45):
        for y in (-0.25, 0.0, 0.25):
            r = np.array([rng.normal(0, 0.02), rng.normal(0, 0.02), rng.uniform(-0.5, 0.5)])
            t = np.array([x, y, 1.0 + rng.normal(0, 0.02)]) - cv2.Rodrigues(r)[0] @ centre
            cv2.imwrite(str(tmp_path / f"vue_{i:03d}.png"), rendre(r, t, tex, ppm, dec))
            i += 1
    with pytest.raises(SystemExit):
        cc.main(["calibrer", "--dossier", str(tmp_path), "--cote", str(COTE)])
    assert not (tmp_path / "calibration.yaml").exists()
