#!/usr/bin/env python3
"""Merge Bobby's learned obstacle-classifier snapshots into one model.

Each learn.json is a pair of cluster centroids (clear floor vs blocked)
over five measured features, plus sample counts. Averaging centroids
naively is wrong when snapshots come from different rooms or lighting:
the brightness term especially is lighting-dependent, and a dark-room
model averaged with a bright-room model produces a centroid that matches
neither room.

This tool merges the way the robot itself adapts: each snapshot votes
with the weight of its sample count, and the merge is weighted by
evidence. Snapshots with more samples dominate; a hand-measured
baseline with 8 samples cannot drag a 2,000-sample live model around.

Usage:
  python tools/bobby_merge_models.py models/*.json runs/*/learn.json \
      --out models/learn-merged.json

With no inputs listed, merges every learn*.json in models/ and every
runs/*/learn.json, so a plain `python tools/bobby_merge_models.py`
consolidates the whole history.
"""

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

# Feature fields, in the (clear, block) pairs the learn.json format uses.
# Scales are copied from the newest snapshot; they are constants in the
# explorer (EDGE_SCALE etc.) and identical across snapshots written by
# the same tool generation.
FEATURES = (
    ("Edge", "Std", "Mean", "Canny", "Bimod"),
)
CLEAR_FIELDS = ("clearEdge", "clearStd", "clearMean", "clearCanny", "clearBimod")
BLOCK_FIELDS = ("blockEdge", "blockStd", "blockMean", "blockCanny", "blockBimod")
SCALE_FIELDS = ("edgeScale", "stdScale", "meanScale", "cannyScale", "bimodScale")


def load_snapshot(path):
    """Load one learn.json; returns None when it lacks both centroids."""
    try:
        with open(path, "r", encoding="utf-8-sig") as f:
            data = json.load(f)
    except (OSError, ValueError) as e:
        print(f"WARN: skipping {path} ({e})", file=sys.stderr)
        return None
    if data.get("clearEdge") is None or data.get("blockEdge") is None:
        print(f"WARN: skipping {path} (no centroids)", file=sys.stderr)
        return None
    return data


def weighted_merge(snapshots):
    """Merge snapshots weighted by sample count.

    Each snapshot's weight is its total sample count (clearN + blockN).
    Features missing in a snapshot (pre-OpenCV models have no Canny or
    Bimodality) are merged over only the snapshots that have them, so an
    old model never zeroes out a newer model's OpenCV features.
    """
    merged = {}
    total_weight = 0
    for field in CLEAR_FIELDS + BLOCK_FIELDS:
        values = []
        for snap in snapshots:
            v = snap.get(field)
            if v is None:
                continue
            weight = int(snap.get("clearN", 0)) + int(snap.get("blockN", 0))
            values.append((float(v), max(weight, 1)))
        if not values:
            merged[field] = None
            continue
        weight_sum = sum(w for _v, w in values)
        merged[field] = round(
            sum(v * w for v, w in values) / weight_sum,
            3 if "Bimod" in field else 1,
        )
    merged["clearN"] = sum(int(s.get("clearN", 0)) for s in snapshots)
    merged["blockN"] = sum(int(s.get("blockN", 0)) for s in snapshots)
    # Scales: take the newest snapshot's (they are tool constants).
    newest = max(snapshots, key=lambda s: s.get("measuredAt", ""))
    for field in SCALE_FIELDS:
        if newest.get(field) is not None:
            merged[field] = newest[field]
    servo = newest.get("servo")
    if servo is not None:
        merged["servo"] = servo
    merged["measuredAt"] = datetime.now().strftime("%Y-%m-%d")
    merged["mergedFrom"] = [
        str(Path(p).name) for p in (s.get("_path", "") for s in snapshots)
    ]
    return merged


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("inputs", nargs="*",
                   help="learn.json files to merge (default: models/*.json + runs/*/learn.json)")
    p.add_argument("--out", default="models/learn-merged.json",
                   help="output path for the merged model")
    args = p.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    paths = []
    if args.inputs:
        paths = [Path(i) for i in args.inputs]
    else:
        paths = sorted(repo_root.glob("models/learn*.json"))
        paths += sorted(repo_root.glob("runs/*/learn.json"))
    paths = [p for p in paths if p.is_file() and p.resolve() != Path(args.out).resolve()]

    if len(paths) < 2:
        print("Need at least two snapshots to merge.", file=sys.stderr)
        sys.exit(1)

    snapshots = []
    for path in paths:
        snap = load_snapshot(path)
        if snap is not None:
            snap["_path"] = str(path)
            snapshots.append(snap)

    if len(snapshots) < 2:
        print("Fewer than two readable snapshots; nothing to merge.", file=sys.stderr)
        sys.exit(1)

    merged = weighted_merge(snapshots)
    out_path = Path(args.out)
    if out_path.resolve().parent == (repo_root / "models").resolve():
        out_path.parent.mkdir(exist_ok=True)
    else:
        out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(merged, f, indent=2)

    total_n = merged["clearN"] + merged["blockN"]
    print(f"Merged {len(snapshots)} snapshots ({total_n} samples total):")
    for snap in snapshots:
        n = int(snap.get("clearN", 0)) + int(snap.get("blockN", 0))
        print(f"  {snap['_path']}  ({n} samples)")
    print(f"-> {out_path}")
    print(
        f"   clear(e={merged['clearEdge']} s={merged['clearStd']} "
        f"b={merged['clearMean']}) block(e={merged['blockEdge']} "
        f"s={merged['blockStd']} b={merged['blockMean']})"
    )


if __name__ == "__main__":
    main()
