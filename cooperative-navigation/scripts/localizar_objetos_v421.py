"""V406.4 - YOLO object detection and metric localization."""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[1]

parser = argparse.ArgumentParser()

parser.add_argument(
    "--image",
    default="evidencias/capturas/V406_EXP22_objects.jpg",
)

parser.add_argument(
    "--model",
    default="recursos/models/yolov8n.pt",
)

parser.add_argument(
    "--confidence",
    type=float,
    default=0.25,
)

parser.add_argument(
    "--imgsz",
    type=int,
    default=1280,
)

args = parser.parse_args()

image_path = ROOT / args.image
model_path = ROOT / args.model

if not model_path.is_file():
    raise FileNotFoundError(model_path)

if not image_path.is_file():
    raise FileNotFoundError(image_path)

localization_path = (
    ROOT / "evidencias/localizacao"
    / (
        image_path.stem
        + "_geometric_localization.json"
    )
)

localization = json.loads(
    localization_path.read_text()
)

if Path(localization["image"]).stem != image_path.stem:
    raise RuntimeError("Image and geometry mismatch")

if localization["fixed_markers_used"] != [10, 11, 12, 13]:
    raise RuntimeError("Unexpected reference markers")

geometry = localization["models"]["D_standard"]

H = np.array(
    geometry["homography_image_to_ground"],
    dtype=np.float64,
)

calibration = json.loads(
    (
        ROOT / "calibration/extrinsics_16points"
        / "extrinsics_D_standard.json"
    ).read_text()
)

K = np.array(
    calibration["camera_matrix"],
    dtype=np.float64,
)

D = np.array(
    calibration["distortion_coefficients"],
    dtype=np.float64,
)

image = cv2.imread(str(image_path))

if image is None:
    raise RuntimeError("Cannot read image")

if image.shape[:2] != (3040, 4056):
    raise RuntimeError("Unexpected resolution")

model = YOLO(str(model_path))


def pixel_to_ground(pixel):

    point = np.array(
        pixel,
        dtype=np.float64,
    ).reshape(1, 1, 2)

    corrected = cv2.undistortPoints(
        point, K, D, P=K
    )

    ground = cv2.perspectiveTransform(
        corrected, H
    ).reshape(2)

    if not np.all(np.isfinite(ground)):
        raise RuntimeError("Invalid metric position")

    return ground


print("=" * 70)
print("V418.4.1 - YOLO OBJECT LOCALIZATION")
print("=" * 70)

print("Model:", model_path)
print("Image:", image_path)
print("Device: CPU")
print("Image size for inference:", args.imgsz)

start = time.perf_counter()

prediction = model.predict(
    source=image,
    imgsz=args.imgsz,
    conf=args.confidence,
    device="cpu",
    verbose=False,
)[0]

elapsed_ms = (
    time.perf_counter() - start
) * 1000

objects = []

target_classes = {
    "bottle",
    "cup",
    "can",
    "soda_can",
}

annotated = image.copy()

for index, box in enumerate(prediction.boxes):

    class_id = int(box.cls.item())

    label = str(
        prediction.names[class_id]
    )

    confidence = float(box.conf.item())

    x1, y1, x2, y2 = (
        box.xyxy[0].cpu().tolist()
    )

    contact = [
        (x1 + x2) / 2,
        y2,
    ]

    ground = pixel_to_ground(contact)

    inside = bool(
        0 <= ground[0] <= 100
        and 0 <= ground[1] <= 130
    )

    candidate = (
        label.lower() in target_classes
        and inside
    )

    item = {
        "object_id": index,
        "class_id": class_id,
        "class_name": label,
        "confidence": confidence,
        "bbox_px": [x1, y1, x2, y2],
        "contact_point_px": contact,
        "position_cm": ground.tolist(),
        "inside_arena": inside,
        "target_candidate": candidate,
        "physical_validation_completed": False,
    }

    objects.append(item)

    print(
        f"\nObject {index}: {label}"
        f" | Confidence: {confidence:.3f}"
    )

    print("Contact pixel:", contact)
    print("Position cm:", ground.round(3))
    print("Inside arena:", inside)
    print("Target candidate:", candidate)

    color = (0, 180, 0) if candidate else (0, 150, 255)

    cv2.rectangle(
        annotated,
        (int(x1), int(y1)),
        (int(x2), int(y2)),
        color,
        4,
    )

    cv2.circle(
        annotated,
        tuple(map(int, contact)),
        9,
        (0, 0, 255),
        -1,
    )

    text = (
        f"{label} {confidence:.2f} "
        f"({ground[0]:.1f}, {ground[1]:.1f}) cm"
    )

    cv2.putText(
        annotated,
        text,
        (int(x1), max(35, int(y1) - 15)),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.0,
        color,
        3,
    )

targets = [
    item for item in objects
    if item["target_candidate"]
]

report = {
    "version": "V418.4.1",
    "experiment": "EXP48",
    "image": str(image_path),
    "model": str(model_path),
    "device": "cpu",
    "inference_image_size": args.imgsz,
    "inference_elapsed_ms": elapsed_ms,
    "geometry_source": str(localization_path),
    "fixed_references": [10, 11, 12, 13],
    "reference_rms_cm": geometry["reference_fit_rms_cm"],
    "objects_detected": len(objects),
    "target_candidates": len(targets),
    "objects": objects,
    "robots": geometry["robots"],
    "contact_estimation": "bbox_bottom_center",
    "physical_validation_completed": False,
    "navigation_authorized": False,
}

output_dir = ROOT / "evidencias/objetos"
output_dir.mkdir(parents=True, exist_ok=True)

report_path = (
    output_dir / f"{image_path.stem}.json"
)

report_path.write_text(
    json.dumps(report, indent=2, allow_nan=False)
)

annotated_path = (
    output_dir / f"{image_path.stem}_annotated.jpg"
)

if not cv2.imwrite(str(annotated_path), annotated):
    raise RuntimeError("Cannot save annotated image")

print("\n" + "=" * 70)
print("OBJECT LOCALIZATION SUMMARY")
print("=" * 70)

print("Objects detected:", len(objects))
print("Target candidates:", len(targets))
print("Inference elapsed ms:", round(elapsed_ms, 2))
print("Report:", report_path)
print("Annotated image:", annotated_path)
print("NAVIGATION AUTHORIZED: FALSE")
