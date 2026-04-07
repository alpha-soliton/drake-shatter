# drake_shatter

Drop the Drake logo dragon from the air and watch it shatter when it hits the ground.

![demo](assets/drake-shatter.gif)

## What it does

1. `drake.stl` (the Drake logo dragon head) is decomposed into convex pieces with [CoACD](https://github.com/SarahWeiii/CoACD).
2. Each piece is added to a `MultibodyPlant` as a rigid body. Piece 0 is connected to the world by a free `QuaternionFloatingJoint`; every other piece is connected to piece 0 by its own `QuaternionFloatingJoint`.
3. At simulation start all **child** floating joints are `Lock()`ed, so the whole assembly falls as a single rigid body.
4. A simulator monitor reads `ContactResults` every step. On the first contact between any piece and the ground, it calls `Unlock()` on every child joint — the pieces then fly apart carrying the impact momentum.
5. Per-piece colors are sampled from `assets/drake-dragon.png` by projecting each piece's centroid onto the reference image.

## Requirements

- [uv](https://github.com/astral-sh/uv)
- Python 3.10 (pinned via `.python-version`)
- Linux (tested). Drake wheel from PyPI (`drake==1.51.1`).

## Setup

```bash
uv sync
```

## Usage

### 1. Decompose the mesh

```bash
uv run python scripts/decompose.py
```

Writes convex pieces to `assets/pieces/piece_NNN.obj` plus `metadata.json` (centroid, volume, mass, inertia).

Tuning knobs (all optional):

```bash
uv run python scripts/decompose.py \
  --threshold 0.05 \
  --preprocess-resolution 80 \
  --resolution 4000 \
  --max-convex-hull 40
```

- Lower `--threshold` → more pieces, higher fidelity.
- Higher `--preprocess-resolution` → finer detail preserved.
- `--max-convex-hull N` caps the number of pieces (useful for simulation speed).
- `--no-merge` disables the post-merge step.

### 2. Run the simulation

```bash
uv run python -m drake_shatter.main
```

Opens Meshcat on `http://localhost:7000`. The full trajectory is recorded via `StartRecording` / `PublishRecording`, so after it finishes you can scrub the timeline in the Meshcat browser panel. Press Enter in the terminal to release the server.

### 3. Run tests

```bash
uv run pytest
```

## Project layout

```
drake_shatter/
├── assets/
│   ├── drake.stl             # source mesh
│   ├── drake-dragon.png      # reference image used for per-piece coloring
│   ├── drake-shatter.gif     # recorded demo
│   └── pieces/               # CoACD output (gitignored)
├── scripts/
│   └── decompose.py          # CoACD decomposition + metadata
├── src/drake_shatter/
│   ├── build_model.py        # MultibodyPlant construction + coloring
│   ├── shatter_monitor.py    # ContactResults watcher that unlocks joints
│   └── main.py               # Diagram + Meshcat + Simulator entry point
└── tests/                    # pytest unit + smoke tests
```

## Notes

- `weld` joints cannot be locked/unlocked at runtime in Drake, so the rigid assembly is built out of `QuaternionFloatingJoint`s that start Locked. The **root** floating joint (world↔piece0) is never locked — that's what carries the assembly's rigid-body motion while falling.
- `SpatialInertia` is constructed with `MakeFromCentralInertia` (the plain `(mass, p, G)` ctor rejects COM-frame inertias).
- If the discrete solver diverges on complex collisions, either reduce `time_step` in `main.py` or decrease the piece count via `--max-convex-hull`.
