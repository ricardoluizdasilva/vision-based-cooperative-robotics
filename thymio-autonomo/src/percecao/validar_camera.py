
from pathlib import Path
import json

import cv2
import numpy as np


# ==========================================================
# CONFIGURAÇÃO
# ==========================================================

ROOT = Path(__file__).resolve().parents[2]

IMAGE_DIR = (
    ROOT / "evidencias/calibracao_intrinseca/validacao"
)

CALIBRATION_FILE = (
    ROOT / "config/camera/imx500_intrinsics_modelo_simples.json"
)

OUTPUT = (
    ROOT / "config/camera/imx500_intrinsics_validacao.json"
)

PATTERN_SIZE = (9, 6)
SQUARE_SIZE_M = 0.02


# ==========================================================
# CARREGAR CALIBRAÇÃO EXISTENTE
# ==========================================================

if not CALIBRATION_FILE.is_file():
    raise FileNotFoundError(
        f"Ficheiro de calibração inexistente: {CALIBRATION_FILE}"
    )

with CALIBRATION_FILE.open("r", encoding="utf-8") as f:
    calibration = json.load(f)

K = np.asarray(
    calibration["camera_matrix"],
    dtype=np.float64
)

dist = np.asarray(
    calibration["distortion_coefficients"],
    dtype=np.float64
).reshape(-1, 1)

image_size = (
    int(calibration["image_width"]),
    int(calibration["image_height"])
)

if K.shape != (3, 3):
    raise ValueError("A matriz K deve ter dimensão 3x3.")

if dist.size not in (4, 5, 8, 12, 14):
    raise ValueError("Número inválido de coeficientes de distorção.")

if not np.isfinite(K).all() or not np.isfinite(dist).all():
    raise ValueError("Parâmetros intrínsecos inválidos.")

if not np.all(np.diag(K) > 0):
    raise ValueError("A matriz K contém valores diagonais inválidos.")

if tuple(calibration["pattern_size"]) != PATTERN_SIZE:
    raise ValueError("O padrão não corresponde à calibração.")

if not np.isclose(
    calibration["square_size_m"], SQUARE_SIZE_M
):
    raise ValueError("Dimensão dos quadrados incompatível.")

if not IMAGE_DIR.is_dir():
    raise FileNotFoundError(
        f"Pasta de validação inexistente: {IMAGE_DIR}"
    )

print("\n=== CALIBRAÇÃO CARREGADA ===")
print("Ficheiro:", CALIBRATION_FILE)
print("Matriz K:")
print(K)
print("Distorção:", dist.flatten())


# ==========================================================
# PONTOS 3D DO XADREZ
# ==========================================================

object_template = np.zeros(
    (PATTERN_SIZE[0] * PATTERN_SIZE[1], 3),
    dtype=np.float32
)

object_template[:, :2] = (
    np.mgrid[
        0:PATTERN_SIZE[0],
        0:PATTERN_SIZE[1]
    ].T.reshape(-1, 2) * SQUARE_SIZE_M
)


# ==========================================================
# VALIDAR FOTOGRAFIAS INDEPENDENTES
# ==========================================================

results_per_image = {}
rejected = []

paths = sorted(IMAGE_DIR.glob("validacao_*.jpg"))

if not paths:
    raise RuntimeError(
        "Não foram encontradas fotografias validacao_*.jpg."
    )

for path in paths:

    image = cv2.imread(str(path))

    if image is None:
        rejected.append({
            "image": path.name,
            "reason": "Não foi possível ler a imagem"
        })
        print(f"[REJEITADA] {path.name}: leitura")
        continue

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    size = (gray.shape[1], gray.shape[0])

    if size != image_size:
        rejected.append({
            "image": path.name,
            "reason": "Resolução diferente da calibração"
        })
        print(f"[REJEITADA] {path.name}: resolução")
        continue

    found, corners = cv2.findChessboardCornersSB(
        gray,
        PATTERN_SIZE,
        flags=(
            cv2.CALIB_CB_EXHAUSTIVE
            | cv2.CALIB_CB_ACCURACY
        )
    )

    if (
        not found
        or corners is None
        or len(corners) != object_template.shape[0]
    ):
        rejected.append({
            "image": path.name,
            "reason": "Cantos internos não detetados"
        })
        print(f"[REJEITADA] {path.name}: cantos")
        continue

    image_corners = corners.astype(np.float32)

    # Estimar apenas a pose do xadrez.
    # K e dist permanecem fixos.
    success, rvec, tvec = cv2.solvePnP(
        object_template,
        image_corners,
        K,
        dist,
        flags=cv2.SOLVEPNP_ITERATIVE
    )

    if not success:
        rejected.append({
            "image": path.name,
            "reason": "Falha na estimação da pose"
        })
        print(f"[REJEITADA] {path.name}: solvePnP")
        continue

    # Projetar os pontos 3D na imagem usando K e dist fixos
    projected, _ = cv2.projectPoints(
        object_template,
        rvec,
        tvec,
        K,
        dist
    )

    detected_2d = image_corners.reshape(-1, 2)
    projected_2d = projected.reshape(-1, 2)

    point_errors = np.linalg.norm(
        projected_2d - detected_2d,
        axis=1
    )

    rms = float(
        np.sqrt(np.mean(point_errors ** 2))
    )

    mean_error = float(np.mean(point_errors))
    max_error = float(np.max(point_errors))

    results_per_image[path.name] = {
        "rms_reprojection_error_px": rms,
        "mean_point_error_px": mean_error,
        "max_point_error_px": max_error,
        "rotation_vector": rvec.flatten().tolist(),
        "translation_vector_m": tvec.flatten().tolist()
    }

    print(
        f"[VALIDADA] {path.name} | "
        f"RMS={rms:.4f} px | "
        f"Máximo={max_error:.4f} px"
    )


# ==========================================================
# RESUMO
# ==========================================================

if not results_per_image:
    raise RuntimeError(
        "Nenhuma imagem foi validada com sucesso."
    )

image_rms = np.array([
    item["rms_reprojection_error_px"]
    for item in results_per_image.values()
])

global_rms = float(
    np.sqrt(np.mean(image_rms ** 2))
)

mean_image_rms = float(np.mean(image_rms))
max_image_rms = float(np.max(image_rms))

results = {
    "camera": "IMX500",
    "validation_type": "independent_fixed_intrinsics",
    "calibration_file": str(CALIBRATION_FILE),
    "calibration_model": calibration.get(
        "calibration_model", "unknown"
    ),
    "image_width": image_size[0],
    "image_height": image_size[1],
    "pattern_size": list(PATTERN_SIZE),
    "square_size_m": SQUARE_SIZE_M,
    "camera_matrix": K.tolist(),
    "distortion_coefficients": dist.flatten().tolist(),
    "images_found": len(paths),
    "images_validated": len(results_per_image),
    "images_rejected": len(rejected),
    "global_rms_reprojection_px": global_rms,
    "mean_image_rms_px": mean_image_rms,
    "max_image_rms_px": max_image_rms,
    "per_image_results": results_per_image,
    "rejected_images": rejected,
    "validation_status": "experimental"
}


# ==========================================================
# GUARDAR RESULTADOS
# ==========================================================

OUTPUT.parent.mkdir(
    parents=True,
    exist_ok=True
)

with OUTPUT.open("w", encoding="utf-8") as f:
    json.dump(
        results,
        f,
        indent=4,
        ensure_ascii=False
    )


# ==========================================================
# APRESENTAÇÃO
# ==========================================================

print("\n=== VALIDAÇÃO INDEPENDENTE IMX500 ===")

print("Imagens encontradas:", len(paths))
print("Imagens validadas:", len(results_per_image))
print("Imagens rejeitadas:", len(rejected))

print(
    "RMS global:",
    round(global_rms, 4),
    "px"
)

print(
    "RMS médio por imagem:",
    round(mean_image_rms, 4),
    "px"
)

print(
    "Maior RMS individual:",
    round(max_image_rms, 4),
    "px"
)

print("\nResultados guardados em:")
print(OUTPUT)

print(
    "\nNOTA: os parâmetros intrínsecos foram mantidos "
    "fixos. Apenas a pose de cada xadrez foi estimada."
)
