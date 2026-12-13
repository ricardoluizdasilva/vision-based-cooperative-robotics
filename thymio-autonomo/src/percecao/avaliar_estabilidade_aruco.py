
from pathlib import Path
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[2]

DATA_DIR = (
    ROOT / "evidencias/localizacao_3d/teste_estabilidade"
)

EXTRINSICS = (
    ROOT / "config/camera/"
    "imx500_extrinsics_sessao_controlada.json"
)

EXPECTED_CM = np.array([35.0, 20.0, 7.3])


def main():
    with EXTRINSICS.open("r", encoding="utf-8") as f:
        calibration = json.load(f)

    R = np.asarray(
        calibration["rotation_camera_to_arena"],
        dtype=float
    )

    t = np.asarray(
        calibration["translation_camera_to_arena_m"],
        dtype=float
    )

    camera_positions = []
    arena_positions = []
    reprojection_errors = []

    print("\n=== ESTABILIDADE ARUCO — MARCADOR FIXO ===")
    print("Posição esperada:", EXPECTED_CM, "cm")

    for i in range(1, 6):
        path = DATA_DIR / f"fixo_{i}_pose.json"

        with path.open("r", encoding="utf-8") as f:
            pose = json.load(f)

        if pose["marker_id"] != 0:
            raise ValueError(f"ID incorreto: {path.name}")

        camera_xyz = np.asarray(
            pose["translation_camera_m"],
            dtype=float
        )

        arena_xyz = (R @ camera_xyz + t) * 100

        camera_positions.append(camera_xyz * 100)
        arena_positions.append(arena_xyz)

        reprojection_errors.append(
            float(pose["rms_reprojection_px"])
        )

        error_xy = np.linalg.norm(
            arena_xyz[:2] - EXPECTED_CM[:2]
        )

        print(
            f"fixo_{i}: "
            f"X={arena_xyz[0]:.3f} "
            f"Y={arena_xyz[1]:.3f} "
            f"Z={arena_xyz[2]:.3f} cm | "
            f"erro XY={error_xy:.3f} cm"
        )

    camera_positions = np.asarray(camera_positions)
    arena_positions = np.asarray(arena_positions)

    mean_position = arena_positions.mean(axis=0)

    deviations = arena_positions - mean_position

    dispersion_xy = np.linalg.norm(
        deviations[:, :2], axis=1
    )

    errors_xy = np.linalg.norm(
        arena_positions[:, :2] - EXPECTED_CM[:2],
        axis=1
    )

    rms_dispersion = float(
        np.sqrt(np.mean(dispersion_xy ** 2))
    )

    rms_absolute_error = float(
        np.sqrt(np.mean(errors_xy ** 2))
    )

    # Maior distância entre quaisquer duas medições.
    max_pair_distance = 0.0

    for i in range(len(arena_positions)):
        for j in range(i + 1, len(arena_positions)):
            distance = np.linalg.norm(
                arena_positions[i, :2] -
                arena_positions[j, :2]
            )
            max_pair_distance = max(
                max_pair_distance, float(distance)
            )

    print("\n=== RESULTADOS ===")

    print(
        "Posição média (cm):",
        np.round(mean_position, 3)
    )

    print(
        f"RMS dispersão XY: {rms_dispersion:.4f} cm"
    )

    print(
        f"RMS erro absoluto XY: "
        f"{rms_absolute_error:.4f} cm"
    )

    print(
        f"Máxima distância entre estimativas: "
        f"{max_pair_distance:.4f} cm"
    )

    print(
        f"RMS reprojeção médio: "
        f"{np.mean(reprojection_errors):.4f} px"
    )

    report = {
        "test": "fixed_marker_stability",
        "expected_xyz_cm": EXPECTED_CM.tolist(),
        "measurements": 5,
        "mean_arena_xyz_cm": mean_position.tolist(),
        "rms_dispersion_xy_cm": rms_dispersion,
        "rms_absolute_error_xy_cm": rms_absolute_error,
        "max_pairwise_distance_xy_cm": max_pair_distance,
        "reprojection_errors_px": reprojection_errors,
        "camera_positions_cm": camera_positions.tolist(),
        "arena_positions_cm": arena_positions.tolist()
    }

    output = DATA_DIR / "estabilidade_aruco.json"

    with output.open("w", encoding="utf-8") as f:
        json.dump(
            report,
            f,
            indent=4,
            ensure_ascii=False
        )

    print("\nRelatório:", output)


if __name__ == "__main__":
    main()
