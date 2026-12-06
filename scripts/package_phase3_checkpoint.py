#!/usr/bin/env python3
"""Create an auditable Phase 3 deployment checkpoint without altering training output."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import torch


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--threshold", type=float, required=True)
    parser.add_argument("--experiment-name", required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise RuntimeError(f"refusing to overwrite existing checkpoint: {args.output}")

    payload = torch.load(args.source, map_location="cpu", weights_only=False)
    payload["config"]["experiment_name"] = args.experiment_name
    payload["config"].setdefault("predict", {})["threshold"] = args.threshold
    payload["deployment"] = {
        "source_checkpoint": str(args.source.resolve()),
        "threshold": args.threshold,
        "experiment_name": args.experiment_name,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    torch.save(payload, args.output)
    manifest = {
        "checkpoint": str(args.output.resolve()),
        "sha256": sha256(args.output),
        **payload["deployment"],
    }
    manifest_path = args.output.with_suffix(".json")
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
