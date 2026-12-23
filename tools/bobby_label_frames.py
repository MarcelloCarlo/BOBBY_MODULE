#!/usr/bin/env python3
"""Label a run's saved frames with the local VLM (moondream).

Walks runs/<name>/frames/, sends each JPEG to the local vision model, and
writes runs/<name>/labels.json mapping frame name -> one-sentence
description. Frames that fail (model down, garbled) are skipped and
listed under "unlabeled".

Usage:
  python tools/bobby_label_frames.py --run-dir runs/live-2026-12-23-1828-moondream
  python tools/bobby_label_frames.py --run-dir <name> --model moondream --every 2
"""

import argparse
import json
import sys
import time
from pathlib import Path

import requests

DEFAULT_MODEL = "moondream"


def describe_frame(img_b64, model, timeout=120):
    """One-sentence description of a frame, or None on failure."""
    try:
        r = requests.post(
            "http://localhost:11434/api/chat",
            json={
                "model": model,
                "messages": [{
                    "role": "user",
                    "content": "What do you see in this image? Answer in one short sentence.",
                    "images": [img_b64],
                }],
                "stream": False,
            },
            timeout=timeout,
        )
        r.raise_for_status()
        text = r.json().get("message", {}).get("content", "").strip()
        if text and 0 < len(text) < 400:
            return text
    except (requests.RequestException, ValueError, KeyError):
        pass
    return None


def main():
    p = argparse.ArgumentParser(description="Label run frames with the local VLM")
    p.add_argument("--run-dir", required=True, help="the runs/<...> folder")
    p.add_argument("--model", default=DEFAULT_MODEL)
    p.add_argument("--every", type=int, default=1,
                   help="label every Nth frame (1 = all)")
    p.add_argument("--timeout", type=int, default=120, help="per-frame seconds")
    args = p.parse_args()

    run_dir = Path(args.run_dir)
    frame_dir = run_dir / "frames"
    if not frame_dir.is_dir():
        print(f"ABORT: {frame_dir} not found")
        sys.exit(1)

    # Ollama reachability check.
    try:
        requests.get("http://localhost:11434/api/version", timeout=3)
    except requests.RequestException:
        print("ABORT: Ollama unreachable at localhost:11434")
        sys.exit(1)

    frames = sorted(frame_dir.glob("f*.jpg"))
    if not frames:
        print("no frames to label")
        sys.exit(0)

    # Merge with existing labels so re-runs only label new frames.
    labels_path = run_dir / "labels.json"
    labels = {}
    if labels_path.exists():
        try:
            labels = json.loads(labels_path.read_text(encoding="utf-8"))
        except ValueError:
            labels = {}

    todo = [f for f in frames if f.name not in labels][::max(1, args.every)]
    print(f"{len(frames)} frames, {len(labels)} already labeled, "
          f"{len(todo)} to label with {args.model}")

    t0 = time.time()
    labeled = 0
    for i, frame in enumerate(todo, 1):
        with open(frame, "rb") as f:
            img_b64 = __import__("base64").b64encode(f.read()).decode()
        desc = describe_frame(img_b64, args.model, args.timeout)
        if desc is not None:
            labels[frame.name] = desc
            labeled += 1
            elapsed = time.time() - t0
            rate = elapsed / i
            eta = rate * (len(todo) - i)
            print(f"[{i}/{len(todo)}] {frame.name}: {desc}  "
                  f"(eta {eta/60:.1f}m)")
            # Persist incrementally: a long batch can be interrupted, and
            # completed work must survive.
            labels_path.write_text(
                json.dumps(labels, indent=2, ensure_ascii=False),
                encoding="utf-8",
            )
        else:
            print(f"[{i}/{len(todo)}] {frame.name}: FAILED (skipped)")
        time.sleep(0.2)

    unlabeled = [f.name for f in frames if f.name not in labels]
    print(f"\ndone: {labeled} newly labeled, {len(labels)} total, "
          f"{len(unlabeled)} unlabeled")
    if unlabeled:
        print(f"unlabeled: {', '.join(unlabeled[:10])}"
              + (" ..." if len(unlabeled) > 10 else ""))


if __name__ == "__main__":
    main()
