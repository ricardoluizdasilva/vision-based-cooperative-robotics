"""
Detecao de objetos na arena utilizando YOLOv8n.

Execucao inicial em CPU no Raspberry Pi 5.
Nao aciona os motores do Thymio.
"""

import argparse
import json
import time
from pathlib import Path

import cv2
from ultralytics import YOLO


# =========================================================
# CONFIGURACAO
# =========================================================

ROOT = Path(__file__).resolve().parents[2]

MODEL_PATH = ROOT / "modelos/yolo/yolov8n.pt"
IMAGE_PATH = ROOT / "evidencias/yolo/arena_teste.jpg"
OUTPUT_DIR = ROOT / "evidencias/yolo"

IMAGE_SIZE = 1280
CONFIDENCE_THRESHOLD = 0.25
IOU_THRESHOLD = 0.45

DEVICE = "cpu"

TARGET_CLASS = "cup"


# =========================================================
# DETECAO DE OBJETOS
# =========================================================

def detetar_objetos(image_path, model_path, image_size, target=TARGET_CLASS, roi=None, target_classes=None):

    if not image_path.is_file():
        raise FileNotFoundError(image_path)

    imagem = cv2.imread(str(image_path))

    if imagem is None:
        raise RuntimeError("Nao foi possivel ler a imagem.")

    altura, largura = imagem.shape[:2]

    print("Imagem:", image_path)
    print("Resolucao:", largura, "x", altura)
    print("Modelo:", model_path)
    print("Dispositivo:", DEVICE)

    model_path.parent.mkdir(parents=True, exist_ok=True)

    model = YOLO(str(model_path))

    x0,y0,x2,y2 = roi or (0,0,largura,altura)
    if not (0 <= x0 < x2 <= largura and 0 <= y0 < y2 <= altura):
        raise ValueError("ROI invalida")
    inicio = time.perf_counter()

    results = model.predict(
        source=imagem[y0:y2,x0:x2],
        imgsz=image_size,
        conf=CONFIDENCE_THRESHOLD,
        iou=IOU_THRESHOLD,
        device=DEVICE,
        verbose=False
    )

    tempo = time.perf_counter() - inicio

    result = results[0]

    objetos = []

    for box in result.boxes:

        class_id = int(box.cls.item())

        classe = result.names[class_id]

        confianca = float(box.conf.item())

        x1, y1, x2, y2 = (
            box.xyxy[0].cpu().tolist()
        )

        x1,x2 = x1+x0,x2+x0
        y1,y2 = y1+y0,y2+y0
        centro_x = (x1 + x2) / 2
        centro_y = (y1 + y2) / 2

        objeto = {
            "class_id": class_id,
            "class_name": classe,
            "confidence": confianca,
            "bounding_box_px": [
                x1, y1, x2, y2
            ],
            "center_px": [
                centro_x, centro_y
            ],
            "ground_reference_px": [
                centro_x, y2
            ],
            "is_target": classe in (target_classes or [target])
        }

        objetos.append(objeto)

    return imagem, objetos, tempo


# =========================================================
# VISUALIZACAO
# =========================================================

def desenhar_objetos(imagem, objetos):

    anotada = imagem.copy()

    for objeto in objetos:

        x1, y1, x2, y2 = map(
            int, objeto["bounding_box_px"]
        )

        cx, cy = map(
            int, objeto["center_px"]
        )

        gx, gy = map(
            int, objeto["ground_reference_px"]
        )

        cor = (
            (0, 255, 0)
            if objeto["is_target"]
            else (255, 150, 0)
        )

        cv2.rectangle(
            anotada,
            (x1, y1),
            (x2, y2),
            cor,
            4
        )

        texto = (
            f'{objeto["class_name"]} '
            f'{objeto["confidence"]:.2f}'
        )

        cv2.putText(
            anotada,
            texto,
            (x1, max(35, y1 - 15)),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.2,
            cor,
            3
        )

        # Centro da bounding box
        cv2.circle(
            anotada,
            (cx, cy),
            8,
            (255, 0, 0),
            -1
        )

        # Referencia aproximada no plano do chao
        cv2.circle(
            anotada,
            (gx, gy),
            10,
            (0, 0, 255),
            -1
        )

    return anotada


# =========================================================
# EXECUCAO PRINCIPAL
# =========================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--image",
        type=Path,
        default=IMAGE_PATH
    )

    parser.add_argument(
        "--model",
        type=Path,
        default=MODEL_PATH
    )

    parser.add_argument(
        "--imgsz",
        type=int,
        default=IMAGE_SIZE
    )

    parser.add_argument(
        "--output-dir",
        type=Path,
        default=OUTPUT_DIR
    )

    parser.add_argument("--target", default=TARGET_CLASS)
    parser.add_argument("--target-classes", nargs="+")
    parser.add_argument("--roi", nargs=4, type=int)
    args = parser.parse_args()

    args.output_dir.mkdir(
        parents=True,
        exist_ok=True
    )

    imagem, objetos, tempo = detetar_objetos(
        args.image,
        args.model,
        args.imgsz, args.target, args.roi, args.target_classes
    )

    anotada = desenhar_objetos(
        imagem,
        objetos
    )

    alvos = [
        objeto for objeto in objetos
        if objeto["is_target"]
    ]

    resultado = {
        "status": "experimental_object_detection",
        "model": str(args.model),
        "image": str(args.image),
        "device": DEVICE,
        "image_resolution_px": [
            imagem.shape[1],
            imagem.shape[0]
        ],
        "inference_image_size": args.imgsz,
        "processing_time_s": tempo,
        "total_objects": len(objetos),
        "target_class": args.target,
        "target_classes": args.target_classes or [args.target],
        "target_detected": len(alvos) > 0,
        "target_count": len(alvos),
        "objects": objetos,
        "ground_reference_validated": False,
        "motores_acionados": False,
        "autorizacao_fisica": False
    }

    output_json = (
        args.output_dir / "objetos_detetados.json"
    )

    output_image = (
        args.output_dir / "objetos_detetados.jpg"
    )

    with open(
        output_json,
        "w",
        encoding="utf-8"
    ) as f:

        json.dump(
            resultado,
            f,
            indent=4,
            ensure_ascii=False
        )

    if not cv2.imwrite(str(output_image), anotada):
        raise RuntimeError("Falha ao guardar a imagem.")

    print("\nRESULTADO DA DETECAO")

    print(json.dumps(
        resultado,
        indent=4,
        ensure_ascii=False
    ))

    print("\nEvidencias:")
    print(output_json)
    print(output_image)


if __name__ == "__main__":
    main()
