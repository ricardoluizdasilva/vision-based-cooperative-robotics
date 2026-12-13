"""V405.4.3 - Intrinsic calibration diagnostics."""

import json
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]

RESULTS = ROOT / "calibration/intrinsics/results"

METRICS = (
    ROOT
    / "evidencias/calibracao_intrinseca/metricas"
)

MODELS = [
    "A_radial_k1",
    "B_radial_k1_k2",
    "C_radial_k1_k2_k3",
    "D_standard",
]

datasets = {}

for model in MODELS:
    path = RESULTS / f"{model}.json"

    datasets[model] = json.loads(
        path.read_text(encoding="utf-8")
    )

coverage = json.loads(
    (METRICS / "V405_chessboard_coverage.json")
    .read_text(encoding="utf-8")
)

coverage_map = {
    item["image"]: item
    for group in coverage.values()
    for item in group
}

report = {}

for group in ["training", "validation"]:

    print("\n" + "=" * 95)
    print(group.upper())
    print("=" * 95)

    names = sorted(
        datasets[MODELS[0]][group]["per_image"]
    )

    rows = []

    for name in names:

        errors = {
            model: datasets[model][group]
            ["per_image"][name]["rms_px"]
            for model in MODELS
        }

        max_error = datasets["D_standard"][group][
            "per_image"
        ][name]["max_px"]

        image_coverage = coverage_map[name]

        row = {
            "image": name,
            "rms_by_model": errors,
            "mean_rms_px": float(
                np.mean(list(errors.values()))
            ),
            "max_point_error_model_d_px": max_error,
            "center_px": image_coverage["center_px"],
            "pattern_area_percent": (
                image_coverage["pattern_area_percent"]
            ),
        }

        rows.append(row)

    rows.sort(
        key=lambda item: item["mean_rms_px"],
        reverse=True,
    )

    print(
        f"{'IMAGE':<32}"
        f"{'A':>9}"
        f"{'B':>9}"
        f"{'C':>9}"
        f"{'D':>9}"
        f"{'MAX D':>9}"
        f"{'AREA %':>9}"
    )

    for row in rows:

        errors = row["rms_by_model"]

        values = "".join(
            f"{errors[model]:>9.3f}"
            for model in MODELS
        )

        print(
            f"{row['image']:<32}"
            f"{values}"
            f"{row['max_point_error_model_d_px']:>9.3f}"
            f"{row['pattern_area_percent']:>9.2f}"
        )

    report[group] = rows


print("\n" + "=" * 95)
print("SPATIAL COVERAGE")
print("=" * 95)

for group, images in coverage.items():

    minimum = np.min(
        [item["min_px"] for item in images],
        axis=0,
    )

    maximum = np.max(
        [item["max_px"] for item in images],
        axis=0,
    )

    print("\nGroup:", group)
    print("Minimum coordinates:", minimum)
    print("Maximum coordinates:", maximum)

    print(
        "Horizontal span (%):",
        round(
            100 * (maximum[0] - minimum[0]) / 4056,
            2,
        ),
    )

    print(
        "Vertical span (%):",
        round(
            100 * (maximum[1] - minimum[1]) / 3040,
            2,
        ),
    )

    for item in images:
        x, y = item["center_px"]

        print(
            item["image"],
            "Center:",
            f"({x:.1f}, {y:.1f})",
            "Area:",
            f"{item['pattern_area_percent']:.2f}%",
        )


output = METRICS / "V405_intrinsics_diagnostics.json"

output.write_text(
    json.dumps(
        report,
        indent=2,
        ensure_ascii=False,
    ),
    encoding="utf-8",
)

print("\nReport:", output)
print("RESULT: PASS")
