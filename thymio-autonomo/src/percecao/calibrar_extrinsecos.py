
from pathlib import Path
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[2]

POSE_DIR = (
    ROOT / "evidencias/localizacao_3d/"
    "nova_sessao_20261123/calibracao"
)

OUTPUT = (
    ROOT / "config/camera/"
    "imx500_extrinsics_20261123.json"
)

# Coordenadas físicas do centro do ArUco, em metros.
# Z = altura do centro do marcador acima do balcão.
REFERENCES = {
    "centro": (
        "aruco_centro_pose.json",
        [0.25, 0.30, 0.073]
    ),
    "esquerda": (
        "aruco_esquerda_pose.json",
        [0.15, 0.30, 0.073]
    ),
    "direita": (
        "aruco_direita_pose.json",
        [0.35, 0.30, 0.073]
    ),
    "superior": (
        "aruco_superior_pose.json",
        [0.25, 0.40, 0.073]
    ),
    "inferior": (
        "aruco_inferior_pose.json",
        [0.25, 0.20, 0.073]
    )
}

def fit_rigid(source, target):
    """
    Estima uma transformação rígida:
        target = R @ source + t

    Não permite reflexão nem alteração de escala.
    """

    if len(source) < 3:
        raise ValueError("São necessários pelo menos 3 pontos.")

    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)

    A = source - source_center
    B = target - target_center

    H = A.T @ B

    U, _, Vt = np.linalg.svd(H)

    R = Vt.T @ U.T

    # Impedir reflexão
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T

    t = target_center - R @ source_center

    return R, t


def transform_points(points, R, t):
    return (R @ points.T).T + t


def main():
    names = []
    camera_points = []
    arena_points = []

    for name, (filename, arena_xyz) in REFERENCES.items():
        path = POSE_DIR / filename

        if not path.is_file():
            raise FileNotFoundError(path)

        with path.open("r", encoding="utf-8") as f:
            data = json.load(f)

        if data.get("marker_id") != 0:
            raise ValueError(f"ID incorreto: {filename}")

        if not np.isclose(data["marker_size_m"], 0.04):
            raise ValueError(
                f"Dimensão do ArUco incorreta: {filename}"
            )

        camera_xyz = np.asarray(
            data["translation_camera_m"],
            dtype=np.float64
        )

        if camera_xyz.shape != (3,):
            raise ValueError(f"Pose inválida: {filename}")

        names.append(name)
        camera_points.append(camera_xyz)
        arena_points.append(arena_xyz)

    source = np.asarray(camera_points, dtype=np.float64)
    target = np.asarray(arena_points, dtype=np.float64)

    if not np.isfinite(source).all():
        raise ValueError("Coordenadas da câmara inválidas.")

    if not np.isfinite(target).all():
        raise ValueError("Coordenadas da arena inválidas.")

    # Ajuste rígido com os cinco pontos
    R, t = fit_rigid(source, target)

    predicted = transform_points(source, R, t)

    residuals = predicted - target

    error_3d_cm = (
        np.linalg.norm(residuals, axis=1) * 100
    )

    error_xy_cm = (
        np.linalg.norm(residuals[:, :2], axis=1) * 100
    )

    rms_3d_cm = float(
        np.sqrt(np.mean(error_3d_cm ** 2))
    )

    rms_xy_cm = float(
        np.sqrt(np.mean(error_xy_cm ** 2))
    )

    # Validação cruzada leave-one-out:
    # cada ponto é previsto por uma transformação
    # calculada com os outros quatro.
    loo_errors_xy_cm = []
    loo_errors_3d_cm = []

    for i in range(len(source)):
        mask = np.arange(len(source)) != i

        R_loo, t_loo = fit_rigid(
            source[mask], target[mask]
        )

        prediction = R_loo @ source[i] + t_loo

        difference = prediction - target[i]

        loo_errors_xy_cm.append(
            float(np.linalg.norm(difference[:2]) * 100)
        )

        loo_errors_3d_cm.append(
            float(np.linalg.norm(difference) * 100)
        )

    print("\n=== CALIBRAÇÃO EXTRÍNSECA IMX500 ===")
    print("Pontos:", len(source))

    print("\nRotação câmara → arena:")
    print(R)

    print("\nTranslação câmara → arena (m):")
    print(t)

    print("\nDeterminante da rotação:")
    print(round(float(np.linalg.det(R)), 6))

    print("\n=== RESÍDUOS DO AJUSTE ===")

    point_results = {}

    for i, name in enumerate(names):
        print(
            f"{name:10s} | "
            f"XY={error_xy_cm[i]:6.2f} cm | "
            f"3D={error_3d_cm[i]:6.2f} cm | "
            f"LOO XY={loo_errors_xy_cm[i]:6.2f} cm"
        )

        point_results[name] = {
            "camera_xyz_m": source[i].tolist(),
            "expected_arena_xyz_m": target[i].tolist(),
            "estimated_arena_xyz_m": predicted[i].tolist(),
            "error_xy_cm": float(error_xy_cm[i]),
            "error_3d_cm": float(error_3d_cm[i]),
            "leave_one_out_error_xy_cm": loo_errors_xy_cm[i],
            "leave_one_out_error_3d_cm": loo_errors_3d_cm[i]
        }

    print("\nRMS XY:", round(rms_xy_cm, 3), "cm")
    print("RMS 3D:", round(rms_3d_cm, 3), "cm")

    print(
        "RMS XY leave-one-out:",
        round(
            float(
                np.sqrt(
                    np.mean(
                        np.square(loo_errors_xy_cm)
                    )
                )
            ),
            3
        ),
        "cm"
    )

    results = {
        "camera": "IMX500",
        "model": "rigid_3d_no_scale",
        "status": "experimental",
        "reference_frame": "arena",
        "units": "meters",
        "marker_size_m": 0.04,
        "marker_center_height_m": 0.073,
        "rotation_camera_to_arena": R.tolist(),
        "translation_camera_to_arena_m": t.tolist(),
        "rms_xy_cm": rms_xy_cm,
        "rms_3d_cm": rms_3d_cm,
        "point_results": point_results,
        "note": (
            "Os resíduos de ajuste não constituem "
            "validação independente. Validar em "
            "posições adicionais antes da navegação."
        )
    }

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)

    with OUTPUT.open("w", encoding="utf-8") as f:
        json.dump(
            results,
            f,
            indent=4,
            ensure_ascii=False
        )

    print("\nResultados guardados em:")
    print(OUTPUT)


if __name__ == "__main__":
    main()
