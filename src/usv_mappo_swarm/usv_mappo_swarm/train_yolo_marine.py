#!/usr/bin/env python3
import os
os.environ["CUDA_VISIBLE_DEVICES"] = ""

import random
import shutil
from pathlib import Path
import cv2
import numpy as np
from ultralytics import YOLO

import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
from marine_renderer import CLASSES, CLASS_TO_ID, render_water_bg, draw_marine_object


def generate_dataset(root: Path, n_train: int = 260, n_val: int = 60):
    if root.exists():
        shutil.rmtree(root)
    for split, count in (("train", n_train), ("val", n_val)):
        (root / "images" / split).mkdir(parents=True, exist_ok=True)
        (root / "labels" / split).mkdir(parents=True, exist_ok=True)
        rng = random.Random(101 if split == "train" else 202)

        for idx in range(count):
            w, h = 320, 240
            img, horizon = render_water_bg(w, h, rng=rng, wave_phase=rng.uniform(0, 6.28))
            placed = []
            labels = []

            n_objs = rng.randint(3, 7)
            for _ in range(n_objs):
                cls_name = rng.choice(CLASSES)
                for _try in range(20):
                    cy = rng.randint(horizon + 18, h - 22)
                    depth_frac = (cy - horizon) / float(max(1, h - horizon))
                    base_scale = 11.0 + depth_frac * 24.0
                    if cls_name == "rock":
                        base_scale *= 1.25
                    cx = rng.randint(24, w - 24)
                    if all(abs(cx - px) > 32 or abs(cy - py) > 24 for px, py in placed):
                        placed.append((cx, cy))
                        x1, y1, x2, y2 = draw_marine_object(img, cls_name, cx, cy, base_scale, rng=rng)
                        bw = (x2 - x1) / float(w)
                        bh = (y2 - y1) / float(h)
                        if bw > 0.03 and bh > 0.03:
                            xc = ((x1 + x2) / 2.0) / float(w)
                            yc = ((y1 + y2) / 2.0) / float(h)
                            labels.append(f"{CLASS_TO_ID[cls_name]} {xc:.6f} {yc:.6f} {bw:.6f} {bh:.6f}")
                        break

            # Subtle camera noise
            noise = np.random.normal(0, 3.0, img.shape).astype(np.int16)
            img = np.clip(img.astype(np.int16) + noise, 0, 255).astype(np.uint8)

            cv2.imwrite(str(root / "images" / split / f"frame_{idx:04d}.jpg"), img)
            (root / "labels" / split / f"frame_{idx:04d}.txt").write_text("\n".join(labels))

    yaml_path = root / "marine_debris.yaml"
    yaml_path.write_text(
        f"path: {root}\n"
        f"train: images/train\n"
        f"val: images/val\n"
        f"names:\n"
        + "".join(f"  {i}: {name}\n" for i, name in enumerate(CLASSES))
    )
    return yaml_path


def main():
    ds_root = Path("/home/shahid/LOTUSim-generic-scenario/datasets/marine_debris_yolo")
    print(f"=== Generating 5-class Marine Debris YOLO Dataset ({CLASSES}) ===")
    yaml_path = generate_dataset(ds_root, n_train=260, n_val=60)
    print(f"Dataset ready -> {yaml_path}")

    base_weights = Path("/home/shahid/LOTUSim-generic-scenario/yolov8n.pt")
    model = YOLO(str(base_weights))
    print("=== Fine-tuning YOLOv8n on CPU (imgsz=320, epochs=12) ===")
    results = model.train(
        data=str(yaml_path),
        epochs=12,
        imgsz=320,
        batch=16,
        device="cpu",
        workers=2,
        project="/home/shahid/LOTUSim-generic-scenario/runs_yolo",
        name="marine_debris_v1",
        exist_ok=True,
        verbose=False,
    )

    best_pt = Path(results.save_dir) / "weights" / "best.pt"
    out_pt = Path("/home/shahid/LOTUSim-generic-scenario/models/marine_debris_yolov8n.pt")
    shutil.copy2(best_pt, out_pt)
    print(f"Saved trained YOLOv8 marine detector -> {out_pt}")

    metrics = model.val(data=str(yaml_path), imgsz=320, device="cpu", verbose=False)
    print(
        f"=== YOLOv8 Validation Metrics ===\n"
        f"  mAP@0.5:      {metrics.box.map50:.4f}\n"
        f"  mAP@0.5:0.95: {metrics.box.map:.4f}\n"
        f"  Precision:    {metrics.box.mp:.4f}\n"
        f"  Recall:       {metrics.box.mr:.4f}"
    )

    res_png = Path(results.save_dir) / "results.png"
    if res_png.exists():
        shutil.copy2(res_png, "/mnt/c/lotusim_scenario_windows/yolov8_training_results.png")
        print("Copied training plot -> C:\\lotusim_scenario_windows\\yolov8_training_results.png")


if __name__ == "__main__":
    main()
