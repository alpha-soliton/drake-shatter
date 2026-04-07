"""Simulator monitor that unlocks all child joints on first ground contact."""
from __future__ import annotations

from pydrake.systems.framework import EventStatus


class ShatterMonitor:
    def __init__(self, plant, child_joints, piece_body_indices, ground_body_index):
        self.plant = plant
        self.child_joints = child_joints
        self.piece_body_indices = set(int(i) for i in piece_body_indices)
        self.ground_body_index = int(ground_body_index)
        self.triggered = False

    def __call__(self, root_context):
        if self.triggered:
            return EventStatus.Succeeded()

        plant_context = self.plant.GetMyContextFromRoot(root_context)
        contact_results = self.plant.get_contact_results_output_port().Eval(plant_context)

        for k in range(contact_results.num_point_pair_contacts()):
            info = contact_results.point_pair_contact_info(k)
            a = int(info.bodyA_index())
            b = int(info.bodyB_index())
            hit_ground = (a == self.ground_body_index) or (b == self.ground_body_index)
            hit_piece = (a in self.piece_body_indices) or (b in self.piece_body_indices)
            if hit_ground and hit_piece:
                for j in self.child_joints:
                    j.Unlock(plant_context)
                self.triggered = True
                break

        return EventStatus.Succeeded()
