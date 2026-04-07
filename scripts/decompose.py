"""Decompose drake.stl into convex pieces via CoACD and dump metadata."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import coacd
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent.parent
SRC_STL = ROOT / "assets" / "drake.stl"
OUT_DIR = ROOT / "assets" / "pieces"
DENSITY = 1000.0  # kg/m^3


def main() -> None:
    ap = argparse.ArgumentParser()
    # Lower threshold / higher resolution = more faithful to the original mesh.
    ap.add_argument("--threshold", type=float, default=0.03,
                    help="CoACD concavity threshold (lower = more pieces, higher fidelity)")
    ap.add_argument("--preprocess-resolution", type=int, default=80,
                    help="CoACD manifold preprocessing voxel resolution")
    ap.add_argument("--resolution", type=int, default=4000,
                    help="CoACD sampling resolution on the surface")
    ap.add_argument("--mcts-iterations", type=int, default=256)
    ap.add_argument("--mcts-max-depth", type=int, default=4)
    ap.add_argument("--mcts-nodes", type=int, default=25)
    ap.add_argument("--max-convex-hull", type=int, default=-1)
    ap.add_argument("--no-merge", action="store_true",
                    help="Disable post-merge step (keeps more pieces, higher fidelity)")
    args = ap.parse_args()

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for old in OUT_DIR.glob("piece_*.obj"):
        old.unlink()

    mesh = trimesh.load(SRC_STL, force="mesh")
    cmesh = coacd.Mesh(np.asarray(mesh.vertices), np.asarray(mesh.faces))
    parts = coacd.run_coacd(
        cmesh,
        threshold=args.threshold,
        preprocess_resolution=args.preprocess_resolution,
        resolution=args.resolution,
        mcts_iterations=args.mcts_iterations,
        mcts_max_depth=args.mcts_max_depth,
        mcts_nodes=args.mcts_nodes,
        max_convex_hull=args.max_convex_hull,
        merge=not args.no_merge,
    )

    entries = []
    for i, (verts, faces) in enumerate(parts):
        piece = trimesh.Trimesh(vertices=np.asarray(verts), faces=np.asarray(faces), process=True)
        fname = f"piece_{i:03d}.obj"
        piece.export(OUT_DIR / fname)

        piece.density = DENSITY
        centroid = piece.center_mass.tolist()
        volume = float(piece.volume)
        mass = float(piece.mass)
        I = piece.moment_inertia  # 3x3 about center of mass
        entries.append(
            {
                "index": i,
                "filename": fname,
                "centroid": centroid,
                "volume": volume,
                "mass": mass,
                "inertia": [
                    float(I[0, 0]),
                    float(I[1, 1]),
                    float(I[2, 2]),
                    float(I[0, 1]),
                    float(I[0, 2]),
                    float(I[1, 2]),
                ],
            }
        )

    (OUT_DIR / "metadata.json").write_text(json.dumps(entries, indent=2))
    print(f"Wrote {len(entries)} pieces to {OUT_DIR}")


if __name__ == "__main__":
    main()
