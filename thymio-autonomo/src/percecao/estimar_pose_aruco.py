
from pathlib import Path
import argparse
import json

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[2]

CALIBRATION_FILE = (
    ROOT / "config/camera/imx500_intrinsics_modelo_simples.json"
)

MARKER_SIZE_M = 0.04
MARKER_ID = 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--image", required=True)
    args = parser.parse_args()

    image_path = Path(args.image)

    if not image_path.is_absolute():
        image_path = ROOT / image_path

    if not image_path.is_file():
        raise FileNotFoundError(image_path)

    with CALIBRATION_FILE.open("r", encoding="utf-8") as f:
        calibration = json.load(f)

    K = np.asarray(
        calibration["camera_matrix"],
        dtype=np.float64
    )

    dist = np.asarray(
        calibration["distortion_coefficients"],
        dtype=np.float64
    )

    image = cv2.imread(str(image_path))

    if image is None:
        raise RuntimeError("Não foi possível ler a imagem.")

    expected_size = (
        calibration["image_width"],
        calibration["image_height"]
    )

    actual_size = (image.shape[1], image.shape[0])

    if actual_size != expected_size:
        raise ValueError(
            f"Resolução incorreta: {actual_size}"
        )

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_4X4_50
    )

    detector = cv2.aruco.ArucoDetector(
        dictionary,
        cv2.aruco.DetectorParameters()
    )

    corners, ids, _ = detector.detectMarkers(gray)

    if ids is None:
        raise RuntimeError("Nenhum marcador ArUco detetado.")

    matches = np.where(
        ids.flatten() == MARKER_ID
    )[0]

    if len(matches) == 0:
        raise RuntimeError("ArUco ID 0 não encontrado.")

    marker_corners = np.asarray(
        corners[int(matches[0])],
        dtype=np.float64
    ).reshape(4, 2)

    half = MARKER_SIZE_M / 2

    # Ordem OpenCV:
    # superior esquerdo, superior direito,
    # inferior direito, inferior esquerdo.
    object_points = np.array([
        [-half,  half, 0],
        [ half,  half, 0],
        [ half, -half, 0],
        [-half, -half, 0]
    ], dtype=np.float64)

    success, rvec, tvec = cv2.solvePnP(
        object_points,
        marker_corners,
        K,
        dist,
        flags=cv2.SOLVEPNP_IPPE_SQUARE
    )

    if not success:
        raise RuntimeError("Falha no solvePnP.")

    projected, _ = cv2.projectPoints(
        object_points,
        rvec,
        tvec,
        K,
        dist
    )

    error = np.linalg.norm(
        projected.reshape(4, 2) - marker_corners,
        axis=1
    )

    rms = float(np.sqrt(np.mean(error ** 2)))

    R, _ = cv2.Rodrigues(rvec)

    position = tvec.flatten()

    print("\n=== POSE 3D ARUCO ID 0 ===")
    print("Imagem:", image_path.name)
    print("X câmara:", round(position[0] * 100, 2), "cm")
    print("Y câmara:", round(position[1] * 100, 2), "cm")
    print("Z câmara:", round(position[2] * 100, 2), "cm")
    print("RMS reprojeção:", round(rms, 4), "px")

    print("\nMatriz de rotação:")
    print(R)
    # Guardar os resultados na mesma pasta da imagem original
    output_dir = image_path.parent
    output_dir.mkdir(parents=True, exist_ok=True)
    annotated = image.copy()

    cv2.aruco.drawDetectedMarkers(
        annotated,
        [marker_corners.reshape(1, 4, 2).astype(np.float32)],
        np.array([[MARKER_ID]], dtype=np.int32)
    )

    cv2.drawFrameAxes(
        annotated,
        K,
        dist,
        rvec,
        tvec,
        MARKER_SIZE_M / 2
    )

    output_image = (
        output_dir / f"{image_path.stem}_pose.jpg"
    )

    cv2.imwrite(str(output_image), annotated)

    result = {
        "image": image_path.name,
        "marker_id": MARKER_ID,
        "marker_size_m": MARKER_SIZE_M,
        "translation_camera_m": position.tolist(),
        "rotation_vector": rvec.flatten().tolist(),
        "rotation_matrix": R.tolist(),
        "rms_reprojection_px": rms,
        "calibration_file": str(CALIBRATION_FILE)
    }

    output_json = (
        output_dir / f"{image_path.stem}_pose.json"
    )

    with output_json.open("w", encoding="utf-8") as f:
        json.dump(result, f, indent=4, ensure_ascii=False)

    print("\nImagem anotada:", output_image)
    print("JSON:", output_json)


if __name__ == "__main__":
    main()
