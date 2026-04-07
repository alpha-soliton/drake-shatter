"""Build a multibody plant containing the CoACD-shattered drake mesh."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from pydrake.geometry import Convex, HalfSpace, ProximityProperties, Rgba
from pydrake.math import RigidTransform, RotationMatrix
from pydrake.multibody.plant import CoulombFriction, MultibodyPlant
from pydrake.multibody.tree import (
    QuaternionFloatingJoint,
    RigidBody,
    SpatialInertia,
)
from pydrake.multibody.tree import RotationalInertia


_FRICTION = CoulombFriction(0.8, 0.6)


def _spatial_inertia_from_entry(entry: dict) -> SpatialInertia:
    mass = float(entry["mass"])
    com = np.asarray(entry["centroid"], dtype=float)
    ixx, iyy, izz, ixy, ixz, iyz = entry["inertia"]
    if mass <= 0.0:
        mass = 1e-6
        I_cm = RotationalInertia(1e-9, 1e-9, 1e-9)
    else:
        I_cm = RotationalInertia(ixx, iyy, izz, ixy, ixz, iyz)
    return SpatialInertia.MakeFromCentralInertia(mass=mass, p_PScm_E=com, I_SScm_E=I_cm)


def _load_reference_image(path: Path):
    from PIL import Image
    img = Image.open(path).convert("RGBA")
    return np.asarray(img)  # shape (H, W, 4), uint8


def _sample_image_color(
    img: np.ndarray,
    centroid_xz: tuple[float, float],
    mesh_bounds_xz: tuple[tuple[float, float], tuple[float, float]],
    search_radius_px: int = 12,
) -> tuple[float, float, float]:
    """Sample a color from the 2D reference image at the projected centroid.

    The reference image is a side view (X = horizontal, Z = vertical). We
    normalize the centroid within the mesh's XZ bounding box, map to pixel
    coordinates, and pick the nearest opaque non-background pixel within a
    small search radius (so pieces whose centroid happens to land on a
    transparent region still get a meaningful color).
    """
    H, W = img.shape[:2]
    (x_min, x_max), (z_min, z_max) = mesh_bounds_xz
    cx, cz = centroid_xz
    u = (cx - x_min) / max(x_max - x_min, 1e-9)
    v = 1.0 - (cz - z_min) / max(z_max - z_min, 1e-9)  # image y axis flipped
    # The dragon in the reference faces left; the STL faces +X (right). Mirror
    # horizontally so the projected centroid lands on the matching side.
    u = 1.0 - u
    px = int(np.clip(round(u * (W - 1)), 0, W - 1))
    py = int(np.clip(round(v * (H - 1)), 0, H - 1))

    best = None
    best_d2 = None
    for dy in range(-search_radius_px, search_radius_px + 1):
        for dx in range(-search_radius_px, search_radius_px + 1):
            x, y = px + dx, py + dy
            if not (0 <= x < W and 0 <= y < H):
                continue
            r, g, b, a = img[y, x]
            if a < 200:
                continue
            # Skip near-white background if any.
            if r > 240 and g > 240 and b > 240:
                continue
            d2 = dx * dx + dy * dy
            if best_d2 is None or d2 < best_d2:
                best = (r, g, b)
                best_d2 = d2
    if best is None:
        return (0.7, 0.2, 0.2)
    r, g, b = best
    return (r / 255.0, g / 255.0, b / 255.0)


def add_shattered_drake(plant: MultibodyPlant, assets_dir: Path) -> dict:
    pieces_dir = assets_dir / "pieces"
    metadata = json.loads((pieces_dir / "metadata.json").read_text())

    ref_path = assets_dir / "drake-dragon.png"
    ref_img = _load_reference_image(ref_path) if ref_path.exists() else None
    xs = [float(e["centroid"][0]) for e in metadata]
    zs = [float(e["centroid"][2]) for e in metadata]
    mesh_bounds_xz = ((min(xs), max(xs)), (min(zs), max(zs)))

    bodies: list[RigidBody] = []
    piece_body_indices: set = set()

    for entry in metadata:
        si = _spatial_inertia_from_entry(entry)
        body = plant.AddRigidBody(f"piece_{entry['index']:03d}", si)
        bodies.append(body)
        piece_body_indices.add(int(body.index()))

        obj_path = pieces_dir / entry["filename"]
        shape = Convex(str(obj_path), 1.0)
        plant.RegisterCollisionGeometry(
            body, RigidTransform(), shape,
            f"piece_{entry['index']:03d}_col", _FRICTION,
        )
        if ref_img is not None:
            r, g, b = _sample_image_color(
                ref_img,
                (float(entry["centroid"][0]), float(entry["centroid"][2])),
                mesh_bounds_xz,
            )
        else:
            r, g, b = 0.7, 0.2, 0.2
        plant.RegisterVisualGeometry(
            body, RigidTransform(), shape,
            f"piece_{entry['index']:03d}_vis", Rgba(r, g, b, 1.0).rgba,
        )

    root_body = bodies[0]

    # Root: floating joint between world and piece 0.
    plant.AddJoint(QuaternionFloatingJoint(
        "root_float",
        plant.world_frame(),
        root_body.body_frame(),
    ))

    # Each remaining piece: floating joint parented to root (will be locked, then unlocked on contact).
    child_joints = []
    for body in bodies[1:]:
        j = plant.AddJoint(QuaternionFloatingJoint(
            f"{body.name()}_float",
            root_body.body_frame(),
            body.body_frame(),
        ))
        child_joints.append(j)

    # Ground: half-space at z=0, normal +z.
    plant.RegisterCollisionGeometry(
        plant.world_body(),
        HalfSpace.MakePose(np.array([0.0, 0.0, 1.0]), np.zeros(3)),
        HalfSpace(),
        "ground_col",
        _FRICTION,
    )
    plant.RegisterVisualGeometry(
        plant.world_body(),
        HalfSpace.MakePose(np.array([0.0, 0.0, 1.0]), np.zeros(3)),
        HalfSpace(),
        "ground_vis",
        Rgba(0.5, 0.5, 0.5, 1.0).rgba,
    )

    return {
        "root_body": root_body,
        "bodies": bodies,
        "child_joints": child_joints,
        "piece_body_indices": piece_body_indices,
        "ground_body_index": int(plant.world_body().index()),
    }
