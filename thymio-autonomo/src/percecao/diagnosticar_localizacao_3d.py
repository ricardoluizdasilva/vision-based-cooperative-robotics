
from pathlib import Path
from itertools import combinations
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[2]

POSE_DIR = (
    ROOT / "evidencias/localizacao_3d/sessao_controlada"
)

CALIBRATION_FILE = (
    ROOT / "config/camera/"
    "imx500_extrinsics_sessao_controlada.json"
)

OUTPUT_FILE = POSE_DIR / "diagnostico_localizacao_3d.json"

# Coordenadas reais em metros.
# Todos os pontos representam o centro do ArUco,
# a 7,3 cm acima da superfície da arena.

POINTS = {
    "centro": ("aruco_centro_pose.json", [0.25, 0.30, 0.073]),
    "esquerda": ("aruco_esquerda_pose.json", [0.15, 0.30, 0.073]),
    "direita": ("aruco_direita_pose.json", [0.35, 0.30, 0.073]),
    "superior": ("aruco_superior_pose.json", [0.25, 0.40, 0.073]),
    "inferior": ("aruco_inferior_pose.json", [0.25, 0.20, 0.073]),
    "esquerda_fundo": (
        "aruco_esquerda_fundo_pose.json",
        [0.15, 0.40, 0.073]
    ),
    "direita_fundo": (
        "aruco_direita_fundo_pose.json",
        [0.35, 0.40, 0.073]
    ),
    "esquerda_frente": (
        "aruco_esquerda_frente_pose.json",
        [0.15, 0.20, 0.073]
    ),
    "direita_frente": (
        "aruco_direita_frente_pose.json",
        [0.35, 0.20, 0.073]
    )
}

CALIBRATION_POINTS = {
    "centro", "esquerda", "direita", "superior", "inferior"
}


def angle_degrees(a, b):
    """Ângulo entre dois vetores, em graus."""
    denominator = np.linalg.norm(a) * np.linalg.norm(b)

    if denominator == 0:
        return float("nan")

    cosine = np.dot(a, b) / denominator
    return float(np.degrees(np.arccos(np.clip(cosine, -1, 1))))


def rms(values):
    values = np.asarray(values, dtype=float)
    return float(np.sqrt(np.mean(values ** 2)))


def main():
    with CALIBRATION_FILE.open("r", encoding="utf-8") as f:
        calibration = json.load(f)

    R = np.asarray(
        calibration["rotation_camera_to_arena"],
        dtype=float
    )
    t = np.asarray(
        calibration["translation_camera_to_arena_m"],
        dtype=float
    )

    if R.shape != (3, 3) or t.shape != (3,):
        raise ValueError("Transformação extrínseca inválida.")

    measurements = {}

    for name, (filename, expected) in POINTS.items():
        path = POSE_DIR / filename

        if not path.exists():
            raise FileNotFoundError(path)

        with path.open("r", encoding="utf-8") as f:
            pose = json.load(f)

        if pose["marker_id"] != 0:
            raise ValueError(f"Marcador incorreto: {filename}")

        if not np.isclose(pose["marker_size_m"], 0.04):
            raise ValueError(f"Tamanho incorreto: {filename}")

        camera_xyz = np.asarray(
            pose["translation_camera_m"],
            dtype=float
        )

        marker_R = np.asarray(
            pose["rotation_matrix"],
            dtype=float
        )

        expected_xyz = np.asarray(expected, dtype=float)

        estimated_xyz = R @ camera_xyz + t

        # Normal ao plano do marcador no referencial da câmara.
        marker_normal = marker_R[:, 2]

        measurements[name] = {
            "group": (
                "calibration"
                if name in CALIBRATION_POINTS
                else "validation"
            ),
            "camera_xyz_m": camera_xyz,
            "expected_xyz_m": expected_xyz,
            "estimated_xyz_m": estimated_xyz,
            "normal_camera": marker_normal,
            "rms_reprojection_px": float(
                pose["rms_reprojection_px"]
            )
        }

    reference_normal = measurements["centro"]["normal_camera"]

    print("\n=== DIAGNÓSTICO DE LOCALIZAÇÃO 3D ===")
    print("\n1. ERROS DE POSIÇÃO")
    print(
        f"{'Ponto':20s} {'dX':>8s} {'dY':>8s} "
        f"{'dZ':>8s} {'Erro XY':>10s}"
    )

    position_results = {}
    calibration_errors = []
    validation_errors = []

    for name, m in measurements.items():
        difference_cm = (
            m["estimated_xyz_m"] - m["expected_xyz_m"]
        ) * 100

        error_xy = float(np.linalg.norm(difference_cm[:2]))

        if m["group"] == "calibration":
            calibration_errors.append(error_xy)
        else:
            validation_errors.append(error_xy)

        orientation_angle = angle_degrees(
            reference_normal,
            m["normal_camera"]
        )

        position_results[name] = {
            "group": m["group"],
            "expected_xyz_cm": (
                m["expected_xyz_m"] * 100
            ).tolist(),
            "estimated_xyz_cm": (
                m["estimated_xyz_m"] * 100
            ).tolist(),
            "error_xyz_cm": difference_cm.tolist(),
            "error_xy_cm": error_xy,
            "normal_angle_vs_center_deg": orientation_angle,
            "rms_reprojection_px": m["rms_reprojection_px"]
        }

        print(
            f"{name:20s} "
            f"{difference_cm[0]:8.2f} "
            f"{difference_cm[1]:8.2f} "
            f"{difference_cm[2]:8.2f} "
            f"{error_xy:10.2f}"
        )

    print("\nRMS XY calibração:", round(rms(calibration_errors), 3), "cm")
    print("RMS XY validação:", round(rms(validation_errors), 3), "cm")

    print("\n2. DISTÂNCIAS ENTRE PONTOS")
    print(
        f"{'Par':39s} {'Real':>7s} "
        f"{'Medida':>9s} {'Desvio':>9s} {'Razão':>8s}"
    )

    pair_results = []

    for name_a, name_b in combinations(POINTS, 2):
        a = measurements[name_a]
        b = measurements[name_b]

        real_distance = float(
            np.linalg.norm(
                a["expected_xyz_m"] - b["expected_xyz_m"]
            ) * 100
        )

        measured_distance = float(
            np.linalg.norm(
                a["camera_xyz_m"] - b["camera_xyz_m"]
            ) * 100
        )

        deviation = measured_distance - real_distance
        ratio = measured_distance / real_distance

        pair_results.append({
            "point_a": name_a,
            "point_b": name_b,
            "real_distance_cm": real_distance,
            "measured_distance_cm": measured_distance,
            "deviation_cm": deviation,
            "scale_ratio": ratio
        })

        pair_name = f"{name_a} / {name_b}"

        print(
            f"{pair_name:39s} "
            f"{real_distance:7.2f} "
            f"{measured_distance:9.2f} "
            f"{deviation:9.2f} "
            f"{ratio:8.3f}"
        )

    print("\n3. ORIENTAÇÃO DO MARCADOR")
    print("Referência: normal do ArUco no ponto central")
    print(
        f"{'Ponto':20s} {'Ângulo':>12s} {'RMS reproj.':>15s}"
    )

    for name, result in position_results.items():
        print(
            f"{name:20s} "
            f"{result['normal_angle_vs_center_deg']:11.2f}° "
            f"{result['rms_reprojection_px']:13.4f} px"
        )

    # Separar os erros de validação por região da arena.
    back_errors = [
        position_results[name]["error_xy_cm"]
        for name in ("esquerda_fundo", "direita_fundo")
    ]

    front_errors = [
        position_results[name]["error_xy_cm"]
        for name in ("esquerda_frente", "direita_frente")
    ]

    print("\n4. COMPARAÇÃO FRENTE / FUNDO")
    print("RMS XY fundo:", round(rms(back_errors), 3), "cm")
    print("RMS XY frente:", round(rms(front_errors), 3), "cm")

    report = {
        "description": "Diagnóstico de localização 3D IMX500",
        "calibration_file": str(CALIBRATION_FILE),
        "calibration_points": 5,
        "validation_points": 4,
        "rms_xy_calibration_cm": rms(calibration_errors),
        "rms_xy_validation_cm": rms(validation_errors),
        "rms_xy_back_cm": rms(back_errors),
        "rms_xy_front_cm": rms(front_errors),
        "positions": position_results,
        "pairwise_distances": pair_results,
        "note": (
            "Análise diagnóstica sem alteração dos "
            "parâmetros de calibração."
        )
    }

    with OUTPUT_FILE.open("w", encoding="utf-8") as f:
        json.dump(report, f, indent=4, ensure_ascii=False)

    print("\nRelatório guardado em:")
    print(OUTPUT_FILE)


if __name__ == "__main__":
    main()
