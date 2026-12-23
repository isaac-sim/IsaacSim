---
name: validation-diff-gifs
description: "Generate per-camera diff GIFs for benchmark capture mismatches and QA-filtered SDG failures. Compare supplied captures with golden images, identify the regressed camera or failed frames, and explain pixel differences."
license: Apache-2.0
metadata:
  author: Chris Dodd <info@nvidia.com>
  permissions:
    - shell
    - filesystem
---

# Validation Difference GIFs

## Purpose

Animate pixel differences between validation captures and golden images to quickly localize benchmark visual regressions.

## Limitations

- Sensitive to tolerance settings and driver/GPU differences in captures.
- Requires existing golden image directories from a benchmark run.

## Troubleshooting

| Error / symptom | Cause | Solution |
|---|---|---|
| No golden directory | Benchmark not run with validation | Generate captures before diffing |
| Full-frame red diff | Tolerance too tight or lighting drift | Adjust per-channel threshold; relight scene |
| GIF empty | Zero changed pixels | Confirm capture and golden paths match resolution |
| "All frames passed" (SDG) | QA report shows no failures | Thresholds may need tightening; pass `-` to diff all frames |
| jq not found (SDG) | QA report filtering requires jq | Install jq or omit the qa_report argument to diff all frames |

Generate per-camera GIF animations showing the pixel-wise difference between captured benchmark images and their golden references. Useful for debugging validation tolerance failures.

## Available Scripts

| Script | Purpose | Arguments |
|---|---|---|
| `scripts/generate_diff_gifs.sh` | Benchmark per-camera diff GIFs (nested `Robots/` layout) | positional args per script header |
| `scripts/sdg_tolerance_diff_gifs.sh` | SDG golden-set diff GIFs (flat `rgb/` layout), optionally filtered to QA-failed frames | positional args per script header |

## Running scripts

Run the bundled shell helpers directly with `bash`; image comparison needs no
Isaac Sim process, Kit build, or `python.sh`. Resolve `scripts/` relative to this
skill's `SKILL.md` (or `${CLAUDE_SKILL_DIR}` when available). Use the nested-layout
helper for benchmark cameras and the flat-layout helper for SDG QA. The helpers
produce `diff_animation.gif`; inspect their arguments before replacing their logic.

The helpers write beside the captured PNGs. If inputs must remain untouched,
create a fresh output directory with `mktemp -d ./output/diff-XXXXXX` after
`mkdir -p ./output`, then copy the selected capture into it and run on that copy.
Keep the golden data read-only. On retry, use a new output directory; do not clear
an existing directory with recursive removal. Report the final GIF paths, frame
counts, and the observed camera/frame differences.

## Prerequisites

- ImageMagick (`composite`, `convert`) must be available on `PATH`.
- A completed validation capture run with matching directory structure to the golden data.

## Paths

Use the capture and golden paths supplied by the user or validation job. The
portable evaluation fixture uses this layout; no simulator benchmark is required:

```
input/benchmarks/validation/camera_regression/capture_20261001/
input/benchmarks/validation/camera_regression/golden/
```

Both share a parallel camera directory tree (e.g. `Robots/Robot_0/front/rgb/`).
These are supplied PNG directories, not a dependency on a robot or ROS runtime.

## Usage

### Select a capture

Select the supplied run for the requested comparison. Do not assume a removed
repository benchmark or search for a new simulator installation.

```bash
CAPTURE="input/benchmarks/validation/camera_regression/capture_20261001"
```

### Run the script

The bundled script is resolved via `${CLAUDE_SKILL_DIR}`; falls back to the canonical repo path `skills/validation-diff-gifs/scripts/`:

```bash
bash "${CLAUDE_SKILL_DIR:-skills/validation-diff-gifs}/scripts/generate_diff_gifs.sh" \
    <captured_run_dir> \
    <golden_benchmark_dir> \
    [amplify] [fps]
```

| Argument | Default | Description |
|---|---|---|
| `captured_run_dir` | (required) | Root of the capture run |
| `golden_benchmark_dir` | (required) | Root of the golden data for the benchmark |
| `amplify` | `10` | Multiply pixel differences by this factor for visibility |
| `fps` | `5` | Frame rate for the output GIF |

### Example

```bash
CAPTURE="input/benchmarks/validation/camera_regression/capture_20261001"
GOLDEN="input/benchmarks/validation/camera_regression/golden"

bash "${CLAUDE_SKILL_DIR:-skills/validation-diff-gifs}/scripts/generate_diff_gifs.sh" "$CAPTURE" "$GOLDEN"
```

## Output

For each `rgb/` directory under the capture, a `diff_animation.gif` is written alongside the captured PNGs:

```
<captured_run_dir>/Robots/.../front_hawk/left/camera_left/rgb/diff_animation.gif
```

- **Black pixels** = identical between captured and golden
- **Brighter pixels** = larger difference (amplified by the `amplify` factor)

## SDG Golden-Set Tolerance Diffs

When capture validation produces a failing `qa_report.json`, use the SDG script to generate diffs only for the frames that tripped tolerance thresholds:

```bash
bash "${CLAUDE_SKILL_DIR:-skills/validation-diff-gifs}/scripts/sdg_tolerance_diff_gifs.sh" \
    <sdg_output_dir> \
    <sdg_golden_dir> \
    [qa_report.json] [amplify] [fps]
```

| Argument | Default | Description |
|---|---|---|
| `sdg_output_dir` | (required) | SDG capture output (flat: `rgb/`, `distance_to_image_plane/`, etc.) |
| `sdg_golden_dir` | (required) | Golden reference with the same flat layout |
| `qa_report.json` | (optional) | Path to QA report; only failed frames are diffed. Pass `-` to diff all. |
| `amplify` | `10` | Pixel difference multiplier |
| `fps` | `5` | Output GIF frame rate |

### SDG Example (CI integration)

```bash
# After a production_capture_qa.py run exits non-zero:
SDG_OUT="/data/sdg_production_run"
SDG_GOLDEN="/data/sdg_golden/warehouse_baseline"
QA_REPORT="$SDG_OUT/qa_report.json"

bash "${CLAUDE_SKILL_DIR:-skills/validation-diff-gifs}/scripts/sdg_tolerance_diff_gifs.sh" \
    "$SDG_OUT" "$SDG_GOLDEN" "$QA_REPORT"

# Outputs:
#   /data/sdg_production_run/rgb/diff_animation.gif
#   /data/sdg_production_run/rgb/diff_failed_frames.txt
#   /data/sdg_production_run/distance_to_image_plane/diff_animation.gif
```

### SDG Output Structure

```
<sdg_output_dir>/
├── rgb/
│   ├── rgb_0000.png ... rgb_0199.png
│   ├── diff_animation.gif          ← animated diff (failed frames only when filtered)
│   └── diff_failed_frames.txt      ← frame indices that tripped thresholds
├── distance_to_image_plane/
│   ├── distance_to_image_plane_0000.npy ...
│   └── diff_animation.gif          ← depth diff (grayscale)
└── qa_report.json                   ← from production_capture_qa.py
```

### Prerequisites (SDG script)

- ImageMagick (`composite`, `convert`)
- `jq` (only when passing a `qa_report.json`)
- Python 3 with `numpy` (for depth `.npy` diffing); `Pillow` optional but recommended

## Interpreting results

Black pixels match the reference; brighter regions show larger amplified differences.

- Uniform low-level noise across the frame → rendering non-determinism (likely acceptable)
- Bright regions concentrated on object edges → sub-pixel movement differences
- Entire frame bright → wrong timestamp match or completely different camera pose
- One camera consistently worse than others → possible per-camera issue (tick rate, initialization)
- SDG: clustered failures at specific frame indices → seed-dependent pose or lighting issue
