# Reproducibility and inspection

## Source identity

The three component trees are selected from the commits recorded in `provenance/SOURCE_VERSIONS.md`. The original file manifest is `provenance/SOURCE_FILES.tsv` and hashes are in `provenance/SHA256SUMS`. The manifest describes the initial selected snapshot; later public redactions or omissions, if any, must be recorded separately and must not be presented as unchanged original evidence.

From the repository root, before any such changes:

```bash
sha256sum --quiet -c provenance/SHA256SUMS && echo 'SOURCE INTEGRITY PASS'
```

## Offline checks

Use an isolated Python environment and review each component's dependency and installation documentation first. Do not import both projects' `src` modules into the same Python process. From the central coordinator directory, with no hardware operation:

```bash
cd cooperative-navigation
export PYTHONPATH="$PWD:$PWD/scripts"
export PYTHONDONTWRITEBYTECODE=1
python3 scripts/run_exp66v_long_r5_mission_v422.py --check
```

The reference LONG-R5 logs reported three sets of 12 synthetic checks. This command is a contract check, not a physical test or a complete dependency audit. Running it from the consolidated snapshot has not yet been confirmed. Earlier experiments depend on specific camera, firmware, geometry and evidence files; some large raw data have been intentionally excluded. The Keyestudio component has its own `pyproject.toml` and `requirements-dev.txt`.

## Hardware reproduction boundary

The source snapshots describe the validated setup but do not constitute a portable hardware release. The rehearsal launcher for a new mission was developed separately and is not part of the frozen source commits unless explicitly added and documented. Use the validated original environments for a supervised demonstration; do not infer authorization for physical operation from the public source. A new mission requires fresh calibration/scene checks, a verified environment and operator review.
