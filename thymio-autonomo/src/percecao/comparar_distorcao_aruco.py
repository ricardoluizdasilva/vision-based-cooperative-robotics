
from pathlib import Path
import json
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]

BASE = (
    ROOT / "evidencias/localizacao_3d/"
    "nova_sessao_20261123/teste_cinco_pontos"
)

CALIBRATION = (
    ROOT / "config/camera/"
    "imx500_intrinsics_modelo_simples.json"
)

POSITIONS = {
    "centro": (25, 30),
    "esquerda_fundo": (15, 40),
    "direita_fundo": (35, 40),
    "esquerda_frente": (15, 20),
    "direita_frente": (35, 20),
}

PAIRS = [
    ("esquerda_fundo", "direita_fundo"),
    ("esquerda_frente", "direita_frente"),
    ("esquerda_fundo", "esquerda_frente"),
    ("direita_fundo", "direita_frente"),
    ("centro", "esquerda_fundo"),
    ("centro", "direita_fundo"),
    ("centro", "esquerda_frente"),
    ("centro", "direita_frente"),
]

with CALIBRATION.open(encoding="utf-8") as f:
    calibration = json.load(f)

K = np.asarray(
    calibration["camera_matrix"], dtype=np.float64
)

dist_original = np.asarray(
    calibration["distortion_coefficients"],
    dtype=np.float64
)

models = {
    "Com distorcao K1": dist_original,
    "Sem distorcao": np.zeros_like(dist_original),
}

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

detector = cv2.aruco.ArucoDetector(
    dictionary, cv2.aruco.DetectorParameters()
)

half = 0.04 / 2

object_points = np.array([
    [-half,  half, 0],
    [ half,  half, 0],
    [ half, -half, 0],
    [-half, -half, 0],
], dtype=np.float64)

corners_by_position = {}

for name in POSITIONS:
    image = cv2.imread(str(BASE / f"{name}.jpg"))

    if image is None:
        raise RuntimeError(f"Imagem indisponivel: {name}")

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    corners, ids, _ = detector.detectMarkers(gray)

    if ids is None or 0 not in ids.flatten():
        raise RuntimeError(f"ArUco ID 0 nao encontrado: {name}")

    index = int(np.where(ids.flatten() == 0)[0][0])

    corners_by_position[name] = (
        np.asarray(corners[index], dtype=np.float64)
        .reshape(4, 2)
    )

print("\n=== COMPARACAO DE MODELOS DE DISTORCAO ===")

for model_name, dist in models.items():
    positions_3d = {}

    for name, marker_corners in corners_by_position.items():
        success, rvec, tvec = cv2.solvePnP(
            object_points,
            marker_corners,
            K,
            dist,
            flags=cv2.SOLVEPNP_IPPE_SQUARE
        )

        if not success:
            raise RuntimeError(f"Falha solvePnP: {name}")

        positions_3d[name] = tvec.reshape(3) * 100

    errors = []

    print(f"\nModelo: {model_name}")

    for a, b in PAIRS:
        expected = np.linalg.norm(
            np.subtract(POSITIONS[a], POSITIONS[b])
        )

        estimated = np.linalg.norm(
            positions_3d[a] - positions_3d[b]
        )

        error = estimated - expected
        errors.append(error)

        print(
            f"{a:18s} -> {b:18s} "
            f"Real={expected:6.2f} "
            f"Estimado={estimated:6.2f} "
            f"Desvio={error:+6.2f} cm"
        )

    rms = np.sqrt(np.mean(np.square(errors)))

    print(f"\nRMS dos desvios de distancia: {rms:.3f} cm")
