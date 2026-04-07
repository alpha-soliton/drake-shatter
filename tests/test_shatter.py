"""Headless integration smoke test for the full shatter simulation."""
from __future__ import annotations

import numpy as np

from drake_shatter.main import build_simulation


def _piece_linear_velocities(plant, plant_context, bodies):
    return np.array([
        plant.EvalBodySpatialVelocityInWorld(plant_context, b).translational()
        for b in bodies
    ])


def test_locked_then_shatter():
    sim = build_simulation(use_meshcat=False)
    plant = sim["plant"]
    plant_context = sim["plant_context"]
    simulator = sim["simulator"]
    monitor = sim["monitor"]
    info = sim["info"]

    child_joints = info["child_joints"]
    bodies = info["bodies"]

    # Initially: monitor not triggered, all child joints locked, root not locked.
    assert monitor.triggered is False
    for j in child_joints:
        assert j.is_locked(plant_context) is True

    # Rigid free-fall phase: advance a short way and confirm pieces move
    # together (identical linear velocities) because child joints are locked.
    simulator.AdvanceTo(0.05)
    assert monitor.triggered is False, "should not have hit ground yet"
    v = _piece_linear_velocities(plant, plant_context, bodies)
    # All piece linear velocities should match the root's velocity closely.
    np.testing.assert_allclose(v, np.broadcast_to(v[0], v.shape), atol=1e-6)
    # Pieces are accelerating under gravity, so vz should be ~ -g * 0.05.
    assert v[0, 2] < -0.1

    # Advance until shatter triggers (drop from ~2 m → contact ~t=0.64 s).
    # Use a generous bound to account for tilt + integration.
    simulator.AdvanceTo(1.5)

    assert monitor.triggered is True, "ShatterMonitor should have fired"
    for j in child_joints:
        assert j.is_locked(plant_context) is False, (
            f"child joint {j.name()} still locked after shatter"
        )
