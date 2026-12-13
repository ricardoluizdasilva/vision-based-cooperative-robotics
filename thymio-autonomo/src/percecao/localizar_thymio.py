
from pathlib import Path
import argparse
import json
import math

import cv2
import numpy as np


# ==========================================================
# CONFIGURAÇÃO
# ==========================================================

ROOT = Path(__file__).resolve().parents[2]

CALIB_DIR = ROOT / "evidencias" / "calibracao"
OUTPUT_DIR = ROOT / "evidencias" / "deteccoes"

H_PATH = CALIB_DIR / "homografia.npy"
CONFIG_PATH = CALIB_DIR / "calibracao_resultados.json"

MARKER_ID = 0

# Ajustar se o marcador não estiver alinhado com
# a frente física do Thymio.
HEADING_OFFSET_DEG = 0.0


def normalize_angle(angle):
    """Normaliza um ângulo para o intervalo [-180, 180)."""
    return (angle + 180.0) % 360.0 - 180.0


def main():
    parser = argparse.ArgumentParser(
        description="Localização do Thymio com ArUco e homografia."
    )
    parser.add_argument(
        "--imagem",
        required=True,
        help="Fotografia capturada pela IMX500."
    )
    args = parser.parse_args()

    if not H_PATH.exists():
        raise FileNotFoundError(H_PATH)

    if not CONFIG_PATH.exists():
        raise FileNotFoundError(CONFIG_PATH)

    H = np.load(H_PATH)

    with open(CONFIG_PATH, encoding="utf-8") as f:
        config = json.load(f)

    width_cm = float(config["arena_width_cm"])
    height_cm = float(config["arena_height_cm"])
    width_px = int(config["rectified_width_px"])
    height_px = int(config["rectified_height_px"])

    image = cv2.imread(args.imagem)

    if image is None:
        raise FileNotFoundError(args.imagem)

    # A imagem deve ter a mesma geometria da imagem
    # utilizada na calibração.
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_4X4_50
    )

    detector = cv2.aruco.ArucoDetector(
        dictionary,
        cv2.aruco.DetectorParameters()
    )

    corners, ids, rejected = detector.detectMarkers(gray)

    if ids is None or MARKER_ID not in ids.flatten():
        print("Thymio (ArUco ID 0) não identificado.")
        return

    index = np.where(ids.flatten() == MARKER_ID)[0][0]

    marker_corners = corners[index][0].astype(np.float32)

    # Centro do marcador na imagem original
    center_image = marker_corners.mean(axis=0)

    # Transformar os quatro cantos para a imagem retificada
    transformed = cv2.perspectiveTransform(
        marker_corners.reshape(1, 4, 2),
        H
    )[0]

    # Centro transformado
    center_rectified = cv2.perspectiveTransform(
        center_image.reshape(1, 1, 2),
        H
    )[0, 0]

    # Converter píxeis retificados em centímetros
    x_cm = (
        center_rectified[0] * width_cm / (width_px - 1)
    )
    y_cm = (
        height_cm
        - center_rectified[1] * height_cm / (height_px - 1)
    )

    # Orientação: direção do centro para o ponto médio
    # da aresta superior do marcador.
    top_mid = (transformed[0] + transformed[1]) / 2.0
    marker_center = transformed.mean(axis=0)

    dx = top_mid[0] - marker_center[0]
    dy = -(top_mid[1] - marker_center[1])

    theta = math.degrees(math.atan2(dy, dx))
    theta = normalize_angle(theta + HEADING_OFFSET_DEG)

    # Anotar imagem
    annotated = image.copy()

    cv2.aruco.drawDetectedMarkers(
        annotated,
        [corners[index]],
        np.array([[MARKER_ID]], dtype=np.int32)
    )

    cx, cy = map(int, np.round(center_image))

    cv2.circle(
        annotated, (cx, cy), 6, (0, 255, 0), -1
    )

    text = (
        f"Thymio X={x_cm:.2f}cm "
        f"Y={y_cm:.2f}cm "
        f"Theta={theta:.1f}deg"
    )

    cv2.putText(
        annotated,
        text,
        (max(10, cx - 100), max(30, cy - 30)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 255, 0),
        2
    )

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    output_image = OUTPUT_DIR / "thymio_localizado.jpg"
    cv2.imwrite(str(output_image), annotated)

    result = {
        "robot": "Thymio",
        "aruco_id": MARKER_ID,
        "x_cm": float(x_cm),
        "y_cm": float(y_cm),
        "theta_deg": float(theta),
        "marker_center_px": center_image.tolist(),
        "heading_offset_deg": HEADING_OFFSET_DEG,
        "coordinate_frame": "arena_bottom_left",
        "position_reference": "marker_center",
        "parallax_compensated": False,
    }

    output_json = OUTPUT_DIR / "thymio_localizado.json"

    with open(output_json, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=4)

    print("\n=== LOCALIZAÇÃO DO THYMIO ===")
    print(f"ArUco ID: {MARKER_ID}")
    print(f"X: {x_cm:.2f} cm")
    print(f"Y: {y_cm:.2f} cm")
    print(f"Orientação: {theta:.2f} graus")
    print(f"Imagem: {output_image}")
    print(f"JSON: {output_json}")
    print("Nota: posição do marcador, sem compensação de altura.")


if __name__ == "__main__":
    main()
    
