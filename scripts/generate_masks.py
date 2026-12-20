#!/usr/bin/env python3
"""Generate MT_ObjSLAM-compatible instance masks for a TUM RGB-D sequence."""

from __future__ import annotations

import argparse
from pathlib import Path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path, help="TUM dataset directory")
    parser.add_argument("--model", default="yolo26n-seg.pt", help="Ultralytics segmentation checkpoint")
    parser.add_argument("--conf", type=float, default=0.35, help="Confidence threshold")
    parser.add_argument("--iou", type=float, default=0.7, help="NMS IoU threshold")
    parser.add_argument("--imgsz", type=int, default=640, help="Inference image size")
    parser.add_argument("--device", default=None, help="Inference device, e.g. cpu, 0, or cuda:0")
    parser.add_argument("--classes", nargs="+", type=int, default=None, help="Optional COCO class IDs to keep")
    parser.add_argument("--limit", type=int, default=None, help="Process only the first N RGB frames")
    parser.add_argument("--overwrite", action="store_true", help="Replace existing masks")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    dataset = args.dataset.resolve()
    rgb_dir = dataset / "rgb"
    frames = sorted(rgb_dir.glob("*.png"))
    if not rgb_dir.is_dir() or not frames:
        raise FileNotFoundError(f"No RGB PNG frames found in {rgb_dir}")
    if args.limit is not None:
        frames = frames[: args.limit]

    try:
        import numpy as np
        from ultralytics import YOLO
    except ImportError as exc:
        raise SystemExit(
            "Install mask dependencies with: python -m pip install -r requirements-masks.txt"
        ) from exc

    model = YOLO(args.model)
    predict_args = {
        "source": [str(frame) for frame in frames],
        "stream": True,
        "conf": args.conf,
        "iou": args.iou,
        "imgsz": args.imgsz,
        "retina_masks": True,
        "verbose": False,
    }
    if args.device is not None:
        predict_args["device"] = args.device
    if args.classes is not None:
        predict_args["classes"] = args.classes

    output_dir = dataset / "pixel_label"
    generated = 0
    skipped = 0
    for frame, result in zip(frames, model.predict(**predict_args)):
        existing = list(output_dir.glob(f"{frame.name}.instance_*.txt"))
        if existing and not args.overwrite:
            skipped += 1
            continue
        if result.masks is None:
            continue
        masks = result.masks.data.detach().cpu().numpy()
        if masks.ndim != 3:
            continue
        for instance_id, mask in enumerate(masks):
            mask_path = output_dir / f"{frame.name}.instance_{instance_id:03d}.txt"
            mask_path.parent.mkdir(parents=True, exist_ok=True)
            np.savetxt(mask_path, (mask > 0.5).astype(np.uint8), fmt="%d")
            generated += 1

    print(f"Processed frames: {len(frames)}")
    print(f"Masks written: {generated}")
    print(f"Frames skipped: {skipped}")
    print(f"Output directory: {output_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
