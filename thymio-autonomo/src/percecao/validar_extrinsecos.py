
from pathlib import Path
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[2]

POSE_DIR = (
    ROOT / "evidencias/localizacao_3d/"
    "nova_sessao_20261123/validacao"
)

CALIBRATION_FILE = (
    ROOT / "config/camera/"
    "imx500_extrinsics_20261123.json"
)

# Coordenadas reais em metros.
# Z = altura do centro do marcador.
REFERENCES = {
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


def main():
    with CALIBRATION_FILE.open(
        "r", encoding="utf-8"
    ) as f:
        calibration = json.load(f)

    R = np.asarray(
        calibration["rotation_camera_to_arena"],
        dtype=np.float64
    )

    t = np.asarray(
        calibration["translation_camera_to_arena_m"],
        dtype=np.float64
    )

    errors_xy = []
    errors_3d = []
    results = {}

    print("\n=== VALIDAÇÃO INDEPENDENTE IMX500 ===")

    for name, (filename, expected_xyz) in REFERENCES.items():
        path = POSE_DIR / filename

        with path.open("r", encoding="utf-8") as f:
            pose = json.load(f)

        if pose["marker_id"] != 0:
            raise ValueError(f"ID ArUco incorreto: {filename}")

        if not np.isclose(pose["marker_size_m"], 0.04):
            raise ValueError(f"Dimensão incorreta: {filename}")

        camera_xyz = np.asarray(
            pose["translation_camera_m"],
            dtype=np.float64
        )

        expected = np.asarray(
            expected_xyz,
            dtype=np.float64
        )

        estimated = R @ camera_xyz + t

        difference = estimated - expected

        error_xy = float(
            np.linalg.norm(difference[:2]) * 100
        )

        error_3d = float(
            np.linalg.norm(difference) * 100
        )

        errors_xy.append(error_xy)
        errors_3d.append(error_3d)

        results[name] = {
            "expected_arena_xyz_m": expected.tolist(),
            "estimated_arena_xyz_m": estimated.tolist(),
            "error_xy_cm": error_xy,
            "error_3d_cm": error_3d
        }

        print(f"\n{name}")
        print(
            "Esperado (cm):",
            np.round(expected * 100, 2)
        )
        print(
            "Estimado (cm):",
            np.round(estimated * 100, 2)
        )
        print(f"Erro XY: {error_xy:.3f} cm")
        print(f"Erro 3D: {error_3d:.3f} cm")

    rms_xy = float(
        np.sqrt(np.mean(np.square(errors_xy)))
    )

    rms_3d = float(
        np.sqrt(np.mean(np.square(errors_3d)))
    )

    print("\n=== RESULTADOS GLOBAIS ===")
    print(f"RMS XY: {rms_xy:.3f} cm")
    print(f"RMS 3D: {rms_3d:.3f} cm")
    print(f"Erro máximo XY: {max(errors_xy):.3f} cm")

    output = POSE_DIR / "validacao_extrinsecos.json"

    with output.open("w", encoding="utf-8") as f:
        json.dump(
            {
                "calibration_file": str(CALIBRATION_FILE),
                "validation_type": "independent_diagonal_points",
                "rms_xy_cm": rms_xy,
                "rms_3d_cm": rms_3d,
                "max_error_xy_cm": max(errors_xy),
                "points": results
            },
            f,
            indent=4,
            ensure_ascii=False
        )

    print("\nResultados guardados em:", output)


if __name__ == "__main__":
    main()
