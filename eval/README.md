# Evaluation

Compares the int8-quantized network running onboard the GAP8 against an fp32
reference on a laptop, both against tape-measured ground truth.

| File | |
|---|---|
| `run_fp32.py` | batch fp32 inference over captured trial folders |
| `plot_pose.py` | per-trial pose traces (x, y, z, phi vs sample) |
| `dump_reference_input.py` | decode `inputs.hex` to PNG — sanity-check what the network actually sees |
| `logs/` | raw GAP8 pose logs, one CSV per ground-truth position |
| `results/comparison.csv` | GAP8 vs fp32 vs ground truth, per trial |
| `results/gap8_vs_fp32.png` | the figure in the top-level README |
| `results/frontnet_data.xlsx` | working spreadsheet the above was derived from |

## Ground truth

Notation `(x, y)` in metres — `x` forward from the drone, `y` lateral, positive
left. Drone stationary, subject standing at tape-measured positions.

`logs/` holds four of the five positions; `(2, 0)` is in the spreadsheet only.
<!-- TODO: add the missing CSV, or say why it is absent. -->

## Log filenames

Renamed from the original `(x,y).csv` form — parentheses and commas break shell
globbing and are invalid on Windows.

| File | Ground-truth position |
|---|---|
| `trial_x1.5_y0.0.csv` | (1.5, 0) |
| `trial_x2.0_y-0.5.csv` | (2, −0.5) |
| `trial_x2.0_y0.5.csv` | (2, 0.5) |
| `trial_x2.5_y0.0.csv` | (2.5, 0) |

Format:

```
Timestamp,track.inf_x,track.inf_y,track.inf_z,track.phi
```

## Capturing new trials

Flash the AI-deck in capture mode first — `STREAM=0` sends no frames:

```bash
tools/flash_gap8.sh capture     # ~0.85 fps, streamer on
tools/capture_trial.sh          # webcam + radio log, 120 s
```

Frames land as `<trial>/camera_raw/00000.png`, 160×160.

## The 96-row crop

Captured frames are 160×160, but the GAP8 network input is 15360 bytes
= 160 × 96. `run_fp32.py --crop top` reproduces this. Using the full frame, or
cropping from the bottom, gives a silently different — and wrong — answer.

## Caveat

The GAP8 network is `frontnet-160x32-bgaug` (background augmentation); the fp32
checkpoint is `Frontnet160x32.pt`. **Different training runs, not just
different precision.** The measured gap is not a quantization result.
