"""The Raycast TSF reader against an object behind a finger (issue #181): the rays start behind the pad, so an
object there must not be read as a contact on the pad."""

from __future__ import annotations

import numpy as np
import omni.timeline
import pytest
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

from _scene import load_gripper, step
from _tactile import GRIPPERS, SIDES, sensor_variants
from tactile import RaycastTactile
from tactile.readers import ray_start

PHYSICS = "Physx_parallel_grip"
PHYSX_HZ = 1000
SETTLE_FRAMES = 30
SAMPLE_FRAMES = 20
FORCE_ACTIVE_N = 0.1  # a taxel "carries force" above this, as in test_tactile_sensor.py
BACK_BOX_PATH = "/World/BackBox"
BACK_BOX_MARGIN = 0.001  # m: the box reaches this far past the outermost covered ray starts in the pad plane
TIP_ROWS = range(4)  # the fingertip case is a wedge, thinnest at row 0: behind these rows the box clears it
BOXES = {  # m along the pad normal: (box front face past the ray starts, box thickness)
    "holding_the_ray_start": (0.001, 0.020),
    "thin_between_ray_start_and_finger": (0.003, 0.002),
}


def _add_back_box(stage, root: str, reader: RaycastTactile, side: str, front: float, thickness: float) -> None:
    """A static box behind the tip rows of the ``side`` pad at the open pose, filtered from the gripper's
    collisions so it cannot push the finger away while the rays still hit it."""
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    finger = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(f"{root}/{side}_inner_finger"))
    frame = finger.RemoveScaleShear()
    inverse = frame.GetInverse()
    inward = SIDES[side]
    origins = [inverse.Transform(ray_start(rel * finger, side, reader.standoff)[0])
               for r, _c, rel, _half in reader.taxels[side] if r in TIP_ROWS]
    low = np.array([min(o[i] for o in origins) for i in range(3)]) - BACK_BOX_MARGIN
    high = np.array([max(o[i] for o in origins) for i in range(3)]) + BACK_BOX_MARGIN
    face = max(inward * o[1] for o in origins) + front
    centre = Gf.Vec3d(float((low[0] + high[0]) / 2), inward * (face - thickness / 2), float((low[2] + high[2]) / 2))
    size = Gf.Vec3d(float(high[0] - low[0]), thickness, float(high[2] - low[2]))
    cube = UsdGeom.Cube.Define(stage, BACK_BOX_PATH)
    cube.CreateSizeAttr(1.0)
    xform = UsdGeom.Xformable(cube)
    xform.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(frame.Transform(centre))
    xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(frame.ExtractRotationQuat())
    xform.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(size)
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    UsdPhysics.FilteredPairsAPI.Apply(cube.GetPrim()).CreateFilteredPairsRel().AddTarget(root)


def _assert_box_is_behind_the_finger(reader: RaycastTactile, side: str) -> None:
    """Fails when a tip-row ray does not meet the box before its own finger, so the test cannot pass for the
    wrong reason."""
    for ray in reader.ray_hits()[side]:
        if ray.row in TIP_ROWS:
            where = f"{side} taxel ({ray.row}, {ray.col})"
            assert ray.object_distances, f"{where}: its ray misses the box"
            assert ray.finger_distances, f"{where}: its ray misses its own fingertip"
            assert min(ray.object_distances) < max(ray.finger_distances), f"{where}: the box is not behind the finger"


@pytest.mark.parametrize("box", BOXES)
@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("gripper", GRIPPERS)
def test_raycast_ignores_back_contact(simulation_app, view, gripper: str, side: str, box: str) -> None:
    """An object behind a finger, holding the ray starts or between them and the finger, reads 0 on its pad."""
    root = f"/World/Gripper/{gripper}"
    reader = RaycastTactile(root, "force")

    def setup(stage):
        scene_prim = next(p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene))
        UsdPhysics.Scene(scene_prim).CreateGravityMagnitudeAttr().Set(0.0)
        PhysxSchema.PhysxSceneAPI.Apply(scene_prim).CreateTimeStepsPerSecondAttr().Set(PHYSX_HZ)
        reader.prepare(stage)
        front, thickness = BOXES[box]
        _add_back_box(stage, root, reader, side, front, thickness)

    load_gripper(simulation_app, gripper, PHYSICS, view, setup=setup, variants=sensor_variants(gripper, "Raycast"))
    step(simulation_app, SETTLE_FRAMES)
    for _ in range(SAMPLE_FRAMES):
        simulation_app.update()
        pad = reader.read()[side]
        assert pad.max() < FORCE_ACTIVE_N, f"a {side} taxel reads {pad.max():.2f} N from the box behind the finger"
    _assert_box_is_behind_the_finger(reader, side)
    omni.timeline.get_timeline_interface().stop()
