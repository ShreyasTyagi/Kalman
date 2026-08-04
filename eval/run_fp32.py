#!/usr/bin/env python3
"""
Run the unquantized (fp32) PULP-Frontnet model over captured trial folders.

Expects:
    <data>/<trial>/camera_raw/00000.png
Each trial folder is one recording (e.g. "(2.5,0)").

Outputs:
    <out>                per-frame predictions
    <out>.summary.csv    per-trial mean/std/min/max for x,y,z,phi
    printed timing       single-frame inference latency (median of N runs)
"""

import argparse
import contextlib
import io
import os
import sys
import glob
import time

import numpy as np
from PIL import Image
import torch

# The saved frames are 160x160, but the GAP8 network consumes only
# 15360 bytes (= 160*96), i.e. 96 of the 160 rows.
NET_H, NET_W = 96, 160
BATCH = 64
WARMUP = 10          # discarded before timing - torch lazily inits threads/allocators


def load_model(pf_dir, model_path):
    sys.path.insert(0, pf_dir)
    from Frontnet.Frontnet import FrontnetModel
    from Frontnet.Utils import ModelManager

    # FrontnetModel prints a torchsummary table on construction; silence it
    with contextlib.redirect_stdout(io.StringIO()):
        model = FrontnetModel(h=NET_H, w=NET_W, c=32, fc_nodes=1920)

    ModelManager.Read(model_path, model)
    model.eval()  # disables dropout - without this every run differs
    n_par = sum(p.numel() for p in model.parameters())
    return model, n_par


def load_frame(path, crop="top"):
    """PNG -> (96,160) float32 of RAW pixel values (no /255)."""
    img = np.array(Image.open(path))
    if img.ndim == 3:
        img = img[:, :, 0]

    h, w = img.shape
    if w != NET_W:
        raise ValueError(f"{path}: width {w}, expected {NET_W}")
    if h < NET_H:
        raise ValueError(f"{path}: height {h}, expected >= {NET_H}")

    img = img[:NET_H, :] if crop == "top" else img[-NET_H:, :]
    return img.astype(np.float32)


def infer(model, arrs):
    """list of (96,160) -> (N,4) numpy."""
    t = torch.from_numpy(np.stack(arrs)).unsqueeze(1)   # (N,1,96,160)
    with torch.no_grad():
        x, y, z, phi = model(t)
    return torch.cat([x, y, z, phi], dim=1).numpy()


def main():
    home = os.path.expanduser("~")
    p = argparse.ArgumentParser()
    p.add_argument("--data", default=os.path.join(home, "eval/data"))
    p.add_argument("--pf", default=os.path.join(home, "pulp-frontnet/PyTorch"))
    p.add_argument("--model", default=None,
                   help="checkpoint (default: <pf>/Models/Frontnet160x32.pt)")
    p.add_argument("--out", default=os.path.join(home, "eval/fp32_results.csv"))
    p.add_argument("--crop", choices=["top", "bottom"], default="top",
                   help="which 96 rows of the 160-row frame the network sees")
    p.add_argument("--limit", type=int, default=None,
                   help="only first N frames per trial")
    args = p.parse_args()

    model_path = args.model or os.path.join(args.pf, "Models", "Frontnet160x32.pt")
    model, n_par = load_model(args.pf, model_path)

    print(f"model   : {os.path.basename(model_path)}  ({n_par:,} parameters)")
    print(f"crop    : {args.crop} {NET_H} rows of 160")
    print(f"torch   : {torch.__version__}, {torch.get_num_threads()} threads")

    trials = sorted(d for d in glob.glob(os.path.join(args.data, "*"))
                    if os.path.isdir(os.path.join(d, "camera_raw")))
    if not trials:
        sys.exit(f"no trial folders with camera_raw/ under {args.data}")

    # ---- inference --------------------------------------------------------
    summary_path = args.out + ".summary.csv"
    hdr = "trial,n," + ",".join(f"{a}_{s}" for a in ("x", "y", "z", "phi")
                                for s in ("mean", "std", "min", "max")) + "\n"

    t_start = time.perf_counter()
    total_frames = 0

    with open(args.out, "w") as fh, open(summary_path, "w") as sf:
        fh.write("trial,frame,x,y,z,phi\n")
        sf.write(hdr)

        print(f"\n{'trial':<14} {'n':>5} {'x_mean':>8} {'x_std':>7} "
              f"{'x_min':>7} {'x_max':>7} {'y_mean':>8} {'z_mean':>8} {'phi_mean':>9}")
        print("-" * 82)

        for d in trials:
            trial = os.path.basename(d)
            frames = sorted(glob.glob(os.path.join(d, "camera_raw", "*.png")))
            if args.limit:
                frames = frames[:args.limit]
            if not frames:
                print(f"{trial:<14} {0:>5}  (no frames)")
                continue

            rows = []
            for i in range(0, len(frames), BATCH):
                chunk = frames[i:i + BATCH]
                out = infer(model, [load_frame(f, args.crop) for f in chunk])
                rows.extend(zip([os.path.basename(f) for f in chunk], out))

            for frame, (x, y, z, phi) in rows:
                fh.write(f"{trial},{frame},{x:.6f},{y:.6f},{z:.6f},{phi:.6f}\n")

            total_frames += len(rows)
            a = np.array([r[1] for r in rows])            # (N,4)
            stats = []
            for k in range(4):
                c = a[:, k]
                stats += [c.mean(), c.std(), c.min(), c.max()]
            sf.write(f"{trial},{len(rows)}," +
                     ",".join(f"{v:.6f}" for v in stats) + "\n")

            print(f"{trial:<14} {len(rows):>5} {a[:,0].mean():>8.3f} "
                  f"{a[:,0].std():>7.3f} {a[:,0].min():>7.3f} {a[:,0].max():>7.3f} "
                  f"{a[:,1].mean():>8.3f} {a[:,2].mean():>8.3f} {a[:,3].mean():>9.3f}")

    elapsed = time.perf_counter() - t_start
    print(f"\n{total_frames} frames in {elapsed:.2f} s  -> {elapsed / total_frames * 1000:.2f} ms/frame  ({total_frames / elapsed:.1f} fps)")

    print(f"\nper-frame -> {args.out}")
    print(f"summary   -> {summary_path}")


if __name__ == "__main__":
    main()
