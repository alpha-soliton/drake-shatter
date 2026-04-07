"""Drop the shattered drake mesh and unlock pieces on ground contact."""
from __future__ import annotations

from pathlib import Path

from pydrake.math import RigidTransform, RollPitchYaw
from pydrake.multibody.plant import AddMultibodyPlantSceneGraph
from pydrake.systems.analysis import Simulator
from pydrake.systems.framework import DiagramBuilder

from drake_shatter.build_model import add_shattered_drake
from drake_shatter.shatter_monitor import ShatterMonitor

ASSETS = Path(__file__).resolve().parent.parent.parent / "assets"


def build_simulation(use_meshcat: bool = False) -> dict:
    builder = DiagramBuilder()
    plant, scene_graph = AddMultibodyPlantSceneGraph(builder, time_step=5e-4)

    info = add_shattered_drake(plant, ASSETS)
    plant.Finalize()

    meshcat = None
    visualizer = None
    if use_meshcat:
        try:
            from pydrake.geometry import Meshcat, MeshcatVisualizer
            meshcat = Meshcat()
            visualizer = MeshcatVisualizer.AddToBuilder(builder, scene_graph, meshcat)
        except Exception as e:  # pragma: no cover - headless fallback
            print(f"[build_simulation] Meshcat unavailable, continuing headless: {e}")

    diagram = builder.Build()
    simulator = Simulator(diagram)
    root_context = simulator.get_mutable_context()
    plant_context = plant.GetMyMutableContextFromRoot(root_context)

    # Drop from 2 m with a slight tilt.
    X_WR = RigidTransform(RollPitchYaw(0.1, 0.2, 0.0), [0.0, 0.0, 2.0])
    plant.SetFreeBodyPose(plant_context, info["root_body"], X_WR)

    for j in info["child_joints"]:
        j.Lock(plant_context)

    monitor = ShatterMonitor(
        plant=plant,
        child_joints=info["child_joints"],
        piece_body_indices=info["piece_body_indices"],
        ground_body_index=info["ground_body_index"],
    )
    simulator.set_monitor(monitor)

    return {
        "diagram": diagram,
        "simulator": simulator,
        "plant": plant,
        "plant_context": plant_context,
        "monitor": monitor,
        "info": info,
        "meshcat": meshcat,
        "visualizer": visualizer,
    }


def main() -> None:
    sim = build_simulation(use_meshcat=True)
    visualizer = sim["visualizer"]
    if visualizer is not None:
        visualizer.StartRecording()
    sim["simulator"].AdvanceTo(5.0)
    if visualizer is not None:
        visualizer.StopRecording()
        visualizer.PublishRecording()
        print("[main] recording published. Open the Meshcat URL and use the timeline.")
        input("[main] press Enter to exit and release the Meshcat server... ")
    print(f"[main] done. shatter triggered = {sim['monitor'].triggered}")


if __name__ == "__main__":
    main()
