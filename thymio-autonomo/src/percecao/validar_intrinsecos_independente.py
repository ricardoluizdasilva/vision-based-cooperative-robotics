
from pathlib import Path
import json

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[2]

IMAGE_DIR = (
    ROOT / "evidencias/calibracao_intrinseca/"
    "nova_sessao_20261123"
)

MODELS_FILE = (
    ROOT / "config/camera/"
    "comparacao_intrinsecos_20261123.json"
)

OUTPUT = IMAGE_DIR / "validacao_intrinsecos_independente.json"

PATTERN_SIZE = (9, 6)
SQUARE_SIZE_M = 0.02
IMAGE_SIZE = (1920, 1080)

object_points = np.zeros(
    (PATTERN_SIZE[0] * PATTERN_SIZE[1], 3),
    dtype=np.float64
)

grid = np.mgrid[
    0:PATTERN_SIZE[0],
    0:PATTERN_SIZE[1]
].T.reshape(-1, 2)

object_points[:, :2] = grid * SQUARE_SIZE_M

with MODELS_FILE.open(encoding="utf-8") as f:
    report = json.load(f)

models = {
    "A_atual": report["A_existing"],
    "B_k1": report["B_k1_refit"],
    "C_standard": report["C_standard"],
}

observations = {}

for i in range(19, 23):
    path = IMAGE_DIR / f"xadrez_{i}.jpg"

    image = cv2.imread(str(path))

    if image is None:
        raise RuntimeError(f"Imagem indisponível: {path}")

    if (image.shape[1], image.shape[0]) != IMAGE_SIZE:
        raise ValueError(f"Resolução incorreta: {path.name}")

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    found, corners = cv2.findChessboardCornersSB(
        gray,
        PATTERN_SIZE,
        flags=(
            cv2.CALIB_CB_EXHAUSTIVE |
            cv2.CALIB_CB_ACCURACY
        )
    )

    if not found or corners is None or len(corners) != 54:
        raise RuntimeError(
            f"Não foram encontrados 54 cantos: {path.name}"
        )

    observations[path.name] = corners.reshape(-1, 2).astype(
        np.float64
    )

results = {}

print("\n=== VALIDAÇÃO INDEPENDENTE — IMX500 ===")

for name, model in models.items():
    K = np.asarray(model["K"], dtype=np.float64)
    D = np.asarray(model["D"], dtype=np.float64)

    image_results = {}
    squared_errors = []

    print(f"\n--- {name} ---")

    for filename, corners in observations.items():
        success, rvec, tvec = cv2.solvePnP(
            object_points,
            corners,
            K,
            D,
            flags=cv2.SOLVEPNP_ITERATIVE
        )

        if not success:
            raise RuntimeError(
                f"Falha solvePnP: {name}/{filename}"
            )

        projected, _ = cv2.projectPoints(
            object_points,
            rvec,
            tvec,
            K,
            D
        )

        residuals = (
            projected.reshape(-1, 2) - corners
        )

        squared = np.sum(residuals ** 2, axis=1)

        rms = float(np.sqrt(np.mean(squared)))

        squared_errors.extend(squared.tolist())

        image_results[filename] = {
            "rms_reprojection_px": rms
        }

        print(f"{filename}: {rms:.4f} px")

    global_rms = float(
        np.sqrt(np.mean(squared_errors))
    )

    results[name] = {
        "global_rms_reprojection_px": global_rms,
        "images": image_results
    }

    print(f"RMS global: {global_rms:.4f} px")

with OUTPUT.open("w", encoding="utf-8") as f:
    json.dump(
        {
            "validation_type": "held_out_chessboard_images",
            "training_images": "xadrez_01 a xadrez_18",
            "validation_images": list(observations),
            "models_file": str(MODELS_FILE),
            "results": results
        },
        f,
        indent=4,
        ensure_ascii=False
    )

print("\n=== RESUMO ===")

for name, data in results.items():
    print(
        f"{name:12s}: "
        f"{data['global_rms_reprojection_px']:.4f} px"
    )

print("\nRelatório:", OUTPUT)
