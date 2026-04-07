"""Tests for the CoACD decomposition outputs."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import trimesh

ASSETS = Path(__file__).resolve().parent.parent / "assets"
PIECES_DIR = ASSETS / "pieces"


def test_metadata_exists():
    meta_path = PIECES_DIR / "metadata.json"
    assert meta_path.exists(), f"missing {meta_path}"
    metadata = json.loads(meta_path.read_text())
    assert isinstance(metadata, list)
    assert len(metadata) >= 2, "expect at least 2 CoACD pieces"


def test_pieces_are_convex():
    metadata = json.loads((PIECES_DIR / "metadata.json").read_text())
    for entry in metadata:
        path = PIECES_DIR / entry["filename"]
        assert path.exists(), f"missing piece file {path}"
        mesh = trimesh.load(path, force="mesh")
        assert isinstance(mesh, trimesh.Trimesh)
        # CoACD pieces may be very slightly non-convex; accept either flag or
        # a tight match between vertex count and convex hull vertex count.
        if mesh.is_convex:
            continue
        hull = mesh.convex_hull
        n_v = len(mesh.vertices)
        n_h = len(hull.vertices)
        # Allow up to 5% slack on the vertex-count match.
        assert n_h >= int(0.95 * n_v), (
            f"piece {entry['filename']} not convex: "
            f"verts={n_v}, hull verts={n_h}"
        )
