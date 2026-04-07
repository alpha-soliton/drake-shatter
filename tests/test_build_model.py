"""Tests for add_shattered_drake plant construction."""
from __future__ import annotations

from pathlib import Path

from pydrake.multibody.plant import AddMultibodyPlantSceneGraph
from pydrake.multibody.tree import QuaternionFloatingJoint
from pydrake.systems.framework import DiagramBuilder

from drake_shatter.build_model import add_shattered_drake

ASSETS = Path(__file__).resolve().parent.parent / "assets"


def _build():
    builder = DiagramBuilder()
    plant, _scene_graph = AddMultibodyPlantSceneGraph(builder, time_step=1e-3)
    info = add_shattered_drake(plant, ASSETS)
    plant.Finalize()
    return plant, info


def test_body_and_joint_counts():
    plant, info = _build()
    n_pieces = len(info["bodies"])
    assert n_pieces >= 2

    # World body + N piece bodies (ground is geometry-only on world).
    assert plant.num_bodies() == n_pieces + 1

    # One floating joint per piece (root_float + N-1 child floats).
    assert plant.num_joints() == n_pieces


def test_child_joints_are_quaternion_floating():
    plant, info = _build()
    for j in info["child_joints"]:
        assert isinstance(j, QuaternionFloatingJoint), (
            f"child joint {j.name()} is {type(j).__name__}"
        )
    assert len(info["child_joints"]) == len(info["bodies"]) - 1


def test_piece_body_indices_match_bodies():
    _, info = _build()
    expected = {int(b.index()) for b in info["bodies"]}
    assert info["piece_body_indices"] == expected
