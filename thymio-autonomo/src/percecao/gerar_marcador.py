
from pathlib import Path
import cv2

# Diretório raiz do projeto
ROOT = Path(__file__).resolve().parents[2]

# Configuração do marcador
MARKER_ID = 0
MARKER_SIZE_PX = 600
DICTIONARY = cv2.aruco.DICT_4X4_50

# Pasta de saída
output_dir = ROOT / "evidencias" / "marcadores"
output_dir.mkdir(parents=True, exist_ok=True)

# Gerar marcador
aruco_dict = cv2.aruco.getPredefinedDictionary(DICTIONARY)

marker = cv2.aruco.generateImageMarker(
    aruco_dict,
    MARKER_ID,
    MARKER_SIZE_PX
)

output_path = output_dir / f"aruco_thymio_id{MARKER_ID}.png"

if not cv2.imwrite(str(output_path), marker):
    raise RuntimeError("Não foi possível guardar o marcador.")

print(f"Marcador criado: {output_path}")
print(f"ID: {MARKER_ID}")
print(f"Dimensão digital: {MARKER_SIZE_PX} x {MARKER_SIZE_PX} px")

