# Bobby learned models

Portable `learn.json` snapshots — the complete self-learning state of the
robot's obstacle classifier. Copy any of these to another machine and seed
a run with it:

```bash
python tools/bobby_auto_learn.py --speed 150 \
  --seed-model models/learn-2026-12-22-tile-floor.json
```

## Why this transfers between machines

The model is a pair of cluster centroids (clear floor vs blocked) over
five measured features. At startup the explorer calibrates on whatever
floor the robot is sitting on; if the seeded model disagrees with that
calibration ground truth, the clear cluster re-anchors automatically
(the rebase). The learned block geometry survives; the lighting-dependent
parts adapt within the first minutes of the run.

## Snapshots

| File | Learned from | Notes |
|---|---|---|
| `learn-2026-11-14-original-hand-measured.json` | Manual measurement, 8+8 samples | The original hand-tuned baseline; kept for reference |
| `learn-2026-12-22-tile-floor.json` | ~2.5 h of live runs on tile floor, day+night lighting | 1095 clear / 2015 block samples; the most-exercised model |

## When to add a snapshot

After a long, healthy run (many forwards, no interventions, good cluster
separation), copy the run's `learn.json` here with a descriptive name:

```
learn-<date>-<surface-or-room>.json
```

The explorer does this automatically: at the end of a run with ≥40
forwards, more forwards than avoids, at most 3 unstuck/corner escapes,
at least 100 learned samples, and well-separated clusters, it copies its
model to `models/learn-<date>-auto.json`.

Snapshots can be consolidated with the merge tool, which weights each
snapshot by its sample count:

```bash
python tools/bobby_merge_models.py            # merges models/ + runs/
```

The compaction tool (`tools/bobby_compact.py`) never touches this folder —
it only prunes `runs/`.
