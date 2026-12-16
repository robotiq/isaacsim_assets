"""Test-side helpers for the TSF-85 tactile sensor: the grippers that carry it, their SensorSim variant
selections and the live heatmap of --gui runs. The readers themselves are grippers/tactile/."""

from __future__ import annotations

from pxr import PhysxSchema, UsdPhysics

from tactile import COLS, ROWS, SIDES
from tactile.plot import TactilePlot

PHYSX_HZ = 1000  # as the fixed-cube test
SETTLE_FRAMES = 30
FORCE_ACTIVE_N = 0.1  # a taxel "carries force" above this

# Each 2F gripper's TSF fingertip variant and its pad collider under <side>_fingertip/visuals/.
FINGERTIPS = {
    "Robotiq_2F_85": ("Tactile_TSF85", "tip_tsf85/TSF_85_case"),
    "Robotiq_2F_140": ("Tactile_TSF140", "tip_tsf140/mesh_0"),
}
GRIPPERS = list(FINGERTIPS)


def sensor_variants(gripper: str, sensor_sim: str) -> list[tuple[str, str]]:
    """The Fingertip / SensorSim selections for ``gripper``'s sensor (``sensor_sim``: Raycast | EffectiveResponse)."""
    return [("Fingertip", FINGERTIPS[gripper][0]), ("SensorSim", sensor_sim)]


def zero_g_scene(stage, hz: int | None) -> None:
    """Zero gravity in the stage's physics scene, stepped at ``hz`` by PhysX when given."""
    scene_prim = next(p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene))
    UsdPhysics.Scene(scene_prim).CreateGravityMagnitudeAttr().Set(0.0)
    if hz:
        PhysxSchema.PhysxSceneAPI.Apply(scene_prim).CreateTimeStepsPerSecondAttr().Set(hz)


__all__ = ["COLS", "ROWS", "SIDES", "TactilePlot", "FINGERTIPS", "GRIPPERS", "sensor_variants", "PHYSX_HZ",
           "SETTLE_FRAMES", "FORCE_ACTIVE_N", "zero_g_scene"]
