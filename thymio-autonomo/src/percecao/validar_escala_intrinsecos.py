
from pathlib import Path
import json
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]

BASE = (
    ROOT / "evidencias/localizacao_3d/"
    "nova_sessao_20261123/teste_cinco_pontos"
)

REPORT = (
    ROOT / "config/camera/"
    "comparacao_intrinsecos_20261123.json"
)

OUTPUT = BASE / "validacao_escala_intrinsecos.json"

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

with REPORT.open(encoding="utf-8") as f:
    calibration = json.load(f)

models = {
    "A_atual": calibration["A_existing"],
    "B_k1": calibration["B_k1_refit"],
    "C_standard": calibration["C_standard"],
}

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

detector = cv2.aruco.ArucoDetector(
    dictionary, cv2.aruco.DetectorParameters()
)

half = 0.02

object_points = np.array([
    [-half, half, 0],
    [half, half, 0],
    [half, -half, 0],
    [-half, -half, 0],
], dtype=np.float64)

corners_by_position = {}

for name in POSITIONS:
    path = BASE / f"{name}.jpg"
    image = cv2.imread(str(path))

    if image is None:
        raise RuntimeError(f"Imagem indisponivel: {path}")

    if image.shape[:2] != (1080, 1920):
        raise ValueError(f"Resolucao inesperada: {path}")

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)

    if ids is None or 0 not in ids.flatten():
        raise RuntimeError(f"ArUco ID 0 nao detetado: {name}")

    index = int(np.where(ids.flatten() == 0)[0][0])

    corners_by_position[name] = np.asarray(
        corners[index], dtype=np.float64
    ).reshape(4, 2)

results = {}

print("\n=== VALIDACAO METRICA DOS MODELOS ===")

for model_name, model in models.items():
    K = np.asarray(model["K"], dtype=np.float64)
    D = np.asarray(model["D"], dtype=np.float64)

    positions = {}
    errors = []
    segments = []

    print(f"\n--- {model_name} ---")

    for name, corners in corners_by_position.items():
        success, rvec, tvec = cv2.solvePnP(
            object_points,
            corners,
            K,
            D,
            flags=cv2.SOLVEPNP_IPPE_SQUARE
        )

        if not success:
            raise RuntimeError(
                f"Falha solvePnP: {model_name}/{name}"
            )

        positions[name] = tvec.reshape(3) * 100

    for a, b in PAIRS:
        expected = float(np.linalg.norm(
            np.subtract(POSITIONS[a], POSITIONS[b])
        ))

        estimated = float(np.linalg.norm(
            positions[a] - positions[b]
        ))

        error = estimated - expected
        errors.append(error)

        segments.append({
            "from": a,
            "to": b,
            "expected_cm": expected,
            "estimated_cm": estimated,
            "error_cm": error,
        })

        print(
            f"{a:18s} -> {b:18s} "
            f"Real={expected:6.2f} "
            f"Estimado={estimated:6.2f} "
            f"Desvio={error:+6.2f} cm"
        )

    rms = float(np.sqrt(np.mean(np.square(errors))))
    bias = float(np.mean(errors))
    max_abs = float(np.max(np.abs(errors)))

    results[model_name] = {
        "rms_distance_error_cm": rms,
        "mean_signed_error_cm": bias,
        "max_absolute_error_cm": max_abs,
        "segments": segments,
    }

    print(f"RMS desvios: {rms:.3f} cm")
    print(f"Desvio medio: {bias:+.3f} cm")
    print(f"Erro absoluto maximo: {max_abs:.3f} cm")

print("\n=== RESUMO ===")

for name, data in results.items():
    print(
        f"{name:12s} | "
        f"RMS={data['rms_distance_error_cm']:.3f} cm | "
        f"Bias={data['mean_signed_error_cm']:+.3f} cm | "
        f"Max={data['max_absolute_error_cm']:.3f} cm"
    )

with OUTPUT.open("w", encoding="utf-8") as f:
    json.dump({
        "validation_type": "known_pairwise_distances",
        "source_calibration": str(REPORT),
        "results": results,
    }, f, indent=4, ensure_ascii=False)

print("\nRelatorio:", OUTPUT)
