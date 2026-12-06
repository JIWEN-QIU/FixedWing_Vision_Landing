#!/usr/bin/env python3
"""Train a from-scratch 4:3 Phase 3 candidate on the 2026-09-11 dataset."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import random
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset, WeightedRandomSampler


ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "ros_ws/src/runway_vision/models/fixed_wing_vm_bundle"
sys.path.insert(0, str(BUNDLE))
from model import LightweightUNet  # noqa: E402
from utils import BCEDiceLoss, seed_everything  # noqa: E402


MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


class RunwayDataset(Dataset):
    def __init__(self, root: Path, rows: list[dict[str, str]], augment: bool) -> None:
        self.root = root
        self.rows = rows
        self.augment = augment

    def __len__(self) -> int:
        return len(self.rows)

    def __getitem__(self, index: int):
        row = self.rows[index]
        bgr = cv2.imread(str(self.root / row["image_relpath"]), cv2.IMREAD_COLOR)
        mask = cv2.imread(str(self.root / row["mask_relpath"]), cv2.IMREAD_GRAYSCALE)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        rgb = cv2.resize(rgb, (320, 240), interpolation=cv2.INTER_AREA)
        mask = cv2.resize(mask, (320, 240), interpolation=cv2.INTER_NEAREST)

        image = rgb.astype(np.float32) / 255.0
        if self.augment:
            if random.random() < 0.75:
                image = image * random.uniform(0.82, 1.18) + random.uniform(-0.10, 0.10)
            if random.random() < 0.30:
                image = np.power(np.clip(image, 0.0, 1.0), random.uniform(0.85, 1.15))
            if random.random() < 0.20:
                image += np.random.normal(
                    0.0, random.uniform(0.005, 0.02), image.shape
                ).astype(np.float32)
            if random.random() < 0.15:
                kernel = random.choice((3, 5))
                image = cv2.GaussianBlur(image, (kernel, kernel), 0)
        image = np.clip(image, 0.0, 1.0)
        tensor = torch.from_numpy(((image - MEAN) / STD).transpose(2, 0, 1)).float()
        target = torch.from_numpy((mask >= 128).astype(np.float32)[None])
        return tensor, target, row["kind"], row["stem"]


def binary_counts(dataset: RunwayDataset) -> tuple[int, int]:
    positive = 0
    total = 0
    for row in dataset.rows:
        mask = cv2.imread(str(dataset.root / row["mask_relpath"]), cv2.IMREAD_GRAYSCALE)
        mask = cv2.resize(mask, (320, 240), interpolation=cv2.INTER_NEAREST)
        positive += int((mask >= 128).sum())
        total += mask.size
    return positive, total - positive


@torch.no_grad()
def predict_all(model, loader, device):
    model.eval()
    records = []
    for images, targets, kinds, stems in loader:
        probs = torch.sigmoid(model(images.to(device))).cpu().numpy()[:, 0]
        targets_np = targets.numpy()[:, 0]
        records.extend(zip(stems, kinds, probs, targets_np))
    return records


def metrics(records, threshold: float) -> dict[str, float]:
    eps = 1e-6
    dice, iou, precision, recall = [], [], [], []
    negative_fp = []
    for _, kind, prob, target in records:
        pred = prob >= threshold
        if kind == "negative":
            negative_fp.append(float(pred.mean()))
            continue
        truth = target >= 0.5
        intersection = float((pred & truth).sum())
        pred_sum, target_sum = float(pred.sum()), float(truth.sum())
        dice.append((2 * intersection + eps) / (pred_sum + target_sum + eps))
        iou.append((intersection + eps) / (pred_sum + target_sum - intersection + eps))
        precision.append((intersection + eps) / (pred_sum + eps))
        recall.append((intersection + eps) / (target_sum + eps))
    return {
        "positive_dice": float(np.mean(dice)),
        "positive_iou": float(np.mean(iou)),
        "positive_precision": float(np.mean(precision)),
        "positive_recall": float(np.mean(recall)),
        "negative_fp_pixel_ratio_mean": float(np.mean(negative_fp)) if negative_fp else 0.0,
        "negative_fp_pixel_ratio_max": float(np.max(negative_fp)) if negative_fp else 0.0,
        "negative_clean_frame_rate": float(np.mean(np.array(negative_fp) == 0.0)) if negative_fp else 1.0,
    }


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--epochs", type=int, default=20)
    parser.add_argument("--batch-size", type=int, default=8)
    parser.add_argument("--base-channels", type=int, default=16)
    parser.add_argument("--threads", type=int, default=8)
    parser.add_argument("--negative-sampler-weight", type=float, default=1.5)
    parser.add_argument("--experiment-name", default="phase3_real_4x3_from_scratch")
    parser.add_argument("--checkpoint-name", default="phase3_4x3_candidate.pt")
    args = parser.parse_args()
    if args.output_dir.exists():
        raise RuntimeError(f"refusing to overwrite existing output: {args.output_dir}")
    args.output_dir.mkdir(parents=True)

    seed_everything(42)
    torch.set_num_threads(args.threads)
    rows = list(csv.DictReader((args.dataset / "manifest.csv").open(encoding="utf-8")))
    train_rows = [row for row in rows if row["split"] == "train"]
    val_rows = [row for row in rows if row["split"] == "val"]
    train = RunwayDataset(args.dataset, train_rows, augment=True)
    val = RunwayDataset(args.dataset, val_rows, augment=False)
    sample_weights = [
        1.0 if row["kind"] == "positive" else args.negative_sampler_weight
        for row in train_rows
    ]
    sampler = WeightedRandomSampler(sample_weights, len(train_rows), replacement=True)
    train_loader = DataLoader(train, batch_size=args.batch_size, sampler=sampler, num_workers=0)
    val_loader = DataLoader(val, batch_size=args.batch_size, shuffle=False, num_workers=0)

    positive_pixels, negative_pixels = binary_counts(train)
    pos_weight = float(np.clip(negative_pixels / max(positive_pixels, 1), 1.0, 6.0))
    device = torch.device("cpu")
    model = LightweightUNet(
        base_channels=args.base_channels,
        dropout=0.1,
        norm_type="groupnorm",
        group_norm_groups=8,
    ).to(device)
    criterion = BCEDiceLoss(0.5, 0.5, pos_weight=pos_weight).to(device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=3e-4, weight_decay=1e-4)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
        optimizer, T_max=args.epochs, eta_min=1e-6
    )

    config = {
        "experiment_name": args.experiment_name,
        "data": {"image_size": [320, 240], "mean": MEAN.tolist(), "std": STD.tolist()},
        "model": {
            "base_channels": args.base_channels,
            "dropout": 0.1,
            "norm_type": "groupnorm",
            "group_norm_groups": 8,
        },
        "train": {
            "epochs": args.epochs,
            "batch_size": args.batch_size,
            "learning_rate": 3e-4,
            "weight_decay": 1e-4,
            "pos_weight": pos_weight,
            "seed": 42,
            "from_scratch": True,
            "negative_sampler_weight": args.negative_sampler_weight,
            "augmentation": {
                "brightness": [-0.10, 0.10],
                "contrast": [0.82, 1.18],
                "gamma": [0.85, 1.15],
                "noise_and_blur": True,
                "offline_augmented_images": False,
            },
        },
        "predict": {"threshold": 0.5},
    }
    (args.output_dir / "config.json").write_text(
        json.dumps(config, indent=2) + "\n", encoding="utf-8"
    )

    checkpoint_path = args.output_dir / args.checkpoint_name
    history = []
    best_score, best_epoch, stale_epochs = -1.0, 0, 0
    started = time.perf_counter()
    for epoch in range(1, args.epochs + 1):
        model.train()
        losses = []
        epoch_started = time.perf_counter()
        for images, targets, _, _ in train_loader:
            optimizer.zero_grad(set_to_none=True)
            loss, _ = criterion(model(images.to(device)), targets.to(device))
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
            optimizer.step()
            losses.append(float(loss.item()))
        scheduler.step()
        current = metrics(predict_all(model, val_loader, device), 0.5)
        score = current["positive_dice"] - 0.5 * current["negative_fp_pixel_ratio_mean"]
        row = {
            "epoch": epoch,
            "train_loss": float(np.mean(losses)),
            "selection_score": score,
            "lr": optimizer.param_groups[0]["lr"],
            "seconds": time.perf_counter() - epoch_started,
            **current,
        }
        history.append(row)
        print(json.dumps(row), flush=True)
        if score > best_score + 0.0005:
            best_score, best_epoch, stale_epochs = score, epoch, 0
            torch.save({
                "epoch": epoch,
                "model_state_dict": model.state_dict(),
                "optimizer_state_dict": optimizer.state_dict(),
                "config": config,
                "metrics": current,
            }, checkpoint_path)
        else:
            stale_epochs += 1
        if epoch >= 8 and stale_epochs >= 5:
            break

    with (args.output_dir / "history.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(history[0]))
        writer.writeheader()
        writer.writerows(history)

    payload = torch.load(checkpoint_path, map_location="cpu", weights_only=False)
    model.load_state_dict(payload["model_state_dict"])
    records = predict_all(model, val_loader, device)
    threshold_rows = []
    for threshold in np.arange(0.25, 0.76, 0.05):
        threshold_rows.append({"threshold": float(threshold), **metrics(records, float(threshold))})
    selected = max(
        threshold_rows,
        key=lambda row: row["positive_dice"] - 0.5 * row["negative_fp_pixel_ratio_mean"],
    )
    payload["config"]["predict"]["threshold"] = selected["threshold"]
    payload["threshold_metrics"] = selected
    torch.save(payload, checkpoint_path)
    report = {
        "checkpoint": str(checkpoint_path),
        "checkpoint_sha256": sha256(checkpoint_path),
        "best_epoch": best_epoch,
        "epochs_completed": len(history),
        "elapsed_seconds": time.perf_counter() - started,
        "selected_threshold": selected,
        "all_thresholds": threshold_rows,
        "validation_scope": (
            "purged temporal development monitor distributed across every source video; "
            "not independent scene or flight-safety evidence"
        ),
    }
    (args.output_dir / "training_report.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, indent=2), flush=True)


if __name__ == "__main__":
    main()
