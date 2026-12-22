#!/usr/bin/env python3
"""Bobby run-history compaction.

The learning data itself (learn.json) is tiny — a fixed-size centroid
model, ~0.3 KB per run — and every copy is precious: each is a snapshot
of what the robot learned in that scene and lighting. The BLOAT is the
saved JPEG frames: 100-700 per run, 20-40 KB each, 139 MB across 57 runs
at the time of writing.

This tool prunes the frames while preserving the learning:

  1. learn.json        — ALWAYS kept (the learning data)
  2. cam.log / auto.log — ALWAYS kept (the behavioral history)
  3. INTERVENTION.md / LLM-INTERVENTION.md — ALWAYS kept (the evidence)
  4. frames/           — pruned by age:
       - runs older than --keep-days (default 3): frames deleted
         entirely, keeping only the newest 6 as a visual record
       - runs older than --archive-days (default 14): the whole run
         folder is compressed to a .zip and the folder removed
  5. tmp-* files       — always deleted (scratch captures)

The newest run is never touched regardless of age.

USAGE
  python bobby_compact.py                 # dry run: show what would happen
  python bobby_compact.py --apply         # actually do it
  python bobby_compact.py --apply --keep-days 7 --archive-days 30
"""

import argparse
import shutil
import zipfile
from datetime import datetime, timedelta
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
RUNS_DIR = REPO_ROOT / "runs"

# Always-preserved files regardless of age.
KEEP_FILES = {
    "learn.json",
    "cam.log",
    "auto.log",
    "INTERVENTION.md",
    "LLM-INTERVENTION.md",
    "llm-restart.log",
}
# Frames kept in old runs as a visual record.
KEEP_FRAME_COUNT = 6


def run_age_days(run_dir, now):
    """Age from the run folder's name (YYYY-MM-DD-HHMM) — stable even if
    files were touched later."""
    try:
        run_time = datetime.strptime(run_dir.name, "%Y-%m-%d-%H%M")
        return (now - run_time).total_seconds() / 86400.0
    except ValueError:
        return None


def compact(dry_run, keep_days, archive_days):
    now = datetime.now()
    run_dirs = sorted(
        [d for d in RUNS_DIR.iterdir() if d.is_dir()],
        key=lambda d: d.name,
    )
    if not run_dirs:
        print("no runs found")
        return

    newest = run_dirs[-1]
    total_freed = 0

    for run_dir in run_dirs:
        age = run_age_days(run_dir, now)
        if run_dir == newest:
            print(f"{run_dir.name}: newest run, untouched")
            continue

        size = sum(f.stat().st_size for f in run_dir.rglob("*") if f.is_file())

        if age is None:
            # Prefixed runs (battery-*, live-*): prune frames by the same
            # age rules using the folder's modification time instead.
            age = (now - datetime.fromtimestamp(run_dir.stat().st_mtime)).total_seconds() / 86400.0

        if age is None:
            # Prefixed runs (battery-*, live-*): prune frames by the same
            # age rules using the folder's modification time instead.
            age = (now - datetime.fromtimestamp(run_dir.stat().st_mtime)).total_seconds() / 86400.0

        if age > archive_days:
            # Archive: zip the whole run (learning + logs + a few frames)
            # and remove the folder. The zip keeps everything important at
            # a fraction of the size (JPEGs do not compress much, but the
            # frame pruning below already removed most of them).
            zip_path = run_dir.with_suffix(".zip")
            if dry_run:
                print(f"{run_dir.name}: {age:.0f}d old -> would archive to {zip_path.name} ({size/(1024*1024):.1f} MB)")
            else:
                # Prune frames to the keep-count first so the zip is small.
                prune_frames(run_dir, KEEP_FRAME_COUNT, dry_run)
                with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zf:
                    for f in run_dir.rglob("*"):
                        if f.is_file():
                            zf.write(f, f.relative_to(run_dir.parent))
                shutil.rmtree(run_dir)
                print(f"{run_dir.name}: archived to {zip_path.name}")
            total_freed += size
            continue

        if age > keep_days:
            # Prune: delete scratch files and all but a few frames.
            freed = prune_frames(run_dir, KEEP_FRAME_COUNT, dry_run)
            if freed > 0:
                verb = "would free" if dry_run else "freed"
                print(f"{run_dir.name}: {age:.0f}d old, {verb} {freed/(1024*1024):.1f} MB of frames")
                total_freed += freed
            else:
                print(f"{run_dir.name}: {age:.0f}d old, already compact")
        else:
            print(f"{run_dir.name}: {age:.0f}d old, kept (within {keep_days}d)")

    verb = "would free" if dry_run else "freed"
    print(f"\ntotal: {verb} {total_freed/(1024*1024):.1f} MB")


def prune_frames(run_dir, keep_count, dry_run):
    """Delete tmp-* scratch files and all but the newest N frames.
    Returns bytes freed."""
    freed = 0
    # Scratch captures.
    for f in run_dir.glob("tmp-*"):
        freed += f.stat().st_size
        if not dry_run:
            f.unlink()
    # Frames: keep the newest N (highest numbers = most recent).
    frames = sorted(run_dir.glob("frames/f*.jpg"))
    for f in frames[:-keep_count] if keep_count < len(frames) else []:
        freed += f.stat().st_size
        if not dry_run:
            f.unlink()
    return freed


def main():
    p = argparse.ArgumentParser(description="Bobby run-history compaction")
    p.add_argument("--apply", action="store_true",
                   help="actually delete/archive (default: dry run)")
    p.add_argument("--keep-days", type=int, default=3,
                   help="runs older than this get frames pruned (default 3)")
    p.add_argument("--archive-days", type=int, default=14,
                   help="runs older than this get zipped and removed (default 14)")
    args = p.parse_args()

    if not args.apply:
        print("DRY RUN (use --apply to execute)\n")
    compact(not args.apply, args.keep_days, args.archive_days)


if __name__ == "__main__":
    main()
