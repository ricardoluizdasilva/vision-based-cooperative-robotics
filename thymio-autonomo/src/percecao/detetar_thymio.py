
from pathlib import Path
import argparse
import cv2

ROOT = Path(__file__).resolve().parents[2]

parser = argparse.ArgumentParser()
parser.add_argument(
    "--imagem",
    required=True,
    help="Caminho para a imagem de teste"
)
args = parser.parse_args()

image = cv2.imread(args.imagem)

if image is None:
    raise FileNotFoundError(
        f"Não foi possível abrir: {args.imagem}"
    )

gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

parameters = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(
    dictionary, parameters
)

corners, ids, rejected = detector.detectMarkers(gray)

if ids is not None:
    cv2.aruco.drawDetectedMarkers(image, corners, ids)

    for marker_id, points in zip(ids.flatten(), corners):
        center = points[0].mean(axis=0)
        x, y = center

        print(
            f"Marcador ID={marker_id} "
            f"| x={x:.1f}px | y={y:.1f}px"
        )

        cv2.circle(
            image,
            (int(x), int(y)),
            6,
            (0, 255, 0),
            -1
        )
else:
    print("Nenhum marcador ArUco identificado.")

output_dir = ROOT / "evidencias" / "deteccoes"
output_dir.mkdir(parents=True, exist_ok=True)

output = output_dir / "deteccao_thymio.jpg"

if not cv2.imwrite(str(output), image):
    raise RuntimeError("Falha ao guardar a imagem.")

print(f"Imagem guardada: {output}")

