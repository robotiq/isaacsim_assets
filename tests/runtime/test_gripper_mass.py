"""The 2F grippers weigh what their CAD weighs.

For each 2F gripper, Fingertip variant and Physics variant: compose the asset (no
simulation) and sum the mass of its rigid bodies. The total must be the CAD assembly's mass
without the coupling, which the asset does not model, with the pads' overmold or silicone at
1200 kg/m3 (the CAD gives them the aluminium's density), the TSF-85 sensors at
28.79 g and the TSF-140 sensors at a weighed 49.48 g. With the default fingertip it
must also equal the SimReady metadata ``mass``. Each body's mass properties must be physically
valid and the left and right bodies alike, and under ``Physics = "None"`` no body carries a mass.
The product sheet's weight (0.9 kg for the 2F-85, 1 kg for the 2F-140) includes the coupling.
"""

from __future__ import annotations

import math

import pytest
from pxr import Sdf, Usd, UsdPhysics

from _scene import REPO

# kg, per Fingertip variant; the first is the default. Each is the CAD assembly's mass, read in the CAD tool, with the
# substitutions of the docstring; no CAD export is committed to re-derive them (issue #190).
CAD_MASS = {
    "Robotiq_2F_85": {"Standard": 0.7929, "Tactile_TSF85": 0.815772},
    "Robotiq_2F_140": {
        "Flat_Overmolded": 0.891474, "Silicone": 0.888499, "V_Groove": 0.902559, "Tactile_TSF140": 0.925597,
    },
}
MASS_TOL = 1e-5  # kg: the rounding of the authored values
PHYSICS = ("Physx_parallel_grip", "Physx_compliant", "Newton_parallel_grip", "Newton_compliant")
CASES = [(g, t, p) for g, tips in CAD_MASS.items() for t in tips for p in PHYSICS]


def _compose(gripper: str, fingertip: str, physics: str) -> Usd.Stage:
    stage = Usd.Stage.CreateInMemory()
    prim = stage.DefinePrim("/Gripper")
    prim.GetReferences().AddReference(str(REPO / "grippers" / gripper / f"{gripper}.usda"))
    prim.GetVariantSet("Fingertip").SetVariantSelection(fingertip)
    prim.GetVariantSet("Physics").SetVariantSelection(physics)
    return stage


def _prims(stage: Usd.Stage) -> list[Usd.Prim]:
    return list(Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()))


def _bodies(stage: Usd.Stage) -> dict[str, Usd.Prim]:
    return {p.GetName(): p for p in _prims(stage) if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.HasAPI(UsdPhysics.MassAPI)}


def _check_body(name: str, body: Usd.Prim) -> None:
    mass = body.GetAttribute("physics:mass").Get()
    i1, i2, i3 = body.GetAttribute("physics:diagonalInertia").Get()
    q = body.GetAttribute("physics:principalAxes").Get()
    assert mass > 0, f"{name}: mass {mass}"
    assert min(i1, i2, i3) > 0, f"{name}: principal moments {(i1, i2, i3)}"
    # each principal moment is at most the sum of the other two (a little slack for the 6-digit rounding)
    assert max(i1, i2, i3) <= (i1 + i2 + i3 - max(i1, i2, i3)) * (1 + 1e-4), f"{name}: moments {(i1, i2, i3)}"
    assert math.isclose(q.GetLength(), 1.0, abs_tol=1e-5), f"{name}: principal axes {q} not a unit quaternion"


def _check_pair(left: Usd.Prim, right: Usd.Prim) -> None:
    """The right body is the left one mirrored or turned about the gripper's Z: same mass, height and lateral reach
    (within 10 um: the CAD assembly is not exactly symmetric)."""
    ml, mr = (b.GetAttribute("physics:mass").Get() for b in (left, right))
    cl, cr = (b.GetAttribute("physics:centerOfMass").Get() for b in (left, right))
    assert math.isclose(ml, mr, rel_tol=1e-5), f"{left.GetName()}: {ml} kg, {right.GetName()}: {mr} kg"
    assert math.isclose(cl[2], cr[2], abs_tol=1e-5), f"{left.GetName()} / right: CoM z {cl[2]} / {cr[2]}"
    assert math.isclose(abs(cl[1]), abs(cr[1]), abs_tol=1e-5), f"{left.GetName()} / right: CoM y {cl[1]} / {cr[1]}"


@pytest.mark.parametrize(("gripper", "fingertip", "physics"), CASES, ids=["-".join(c) for c in CASES])
def test_gripper_mass_matches_cad(simulation_app, gripper: str, fingertip: str, physics: str) -> None:
    stage = _compose(gripper, fingertip, physics)
    bodies = _bodies(stage)
    for name, body in bodies.items():
        _check_body(name, body)
        if name.startswith("left_"):
            _check_pair(body, bodies["right_" + name[len("left_"):]])
    mass = sum(b.GetAttribute("physics:mass").Get() for b in bodies.values())
    expected = CAD_MASS[gripper][fingertip]
    assert abs(mass - expected) < MASS_TOL, (
        f"{gripper} {fingertip} {physics}: the bodies weigh {mass:.6f} kg, the CAD {expected:.6f} kg"
    )
    if fingertip != next(iter(CAD_MASS[gripper])):
        return
    meta = Sdf.Layer.FindOrOpen(str(REPO / "grippers" / gripper / f"{gripper}.usda")).customLayerData
    assert abs(meta["SimReady_Metadata"]["mass"] - mass) < MASS_TOL, (
        f"{gripper}: SimReady_Metadata mass {meta['SimReady_Metadata']['mass']} kg, the bodies {mass:.6f} kg"
    )


@pytest.mark.parametrize(("gripper", "fingertip"), [(g, t) for g, tips in CAD_MASS.items() for t in tips])
def test_no_mass_without_physics(simulation_app, gripper: str, fingertip: str) -> None:
    names = set(_bodies(_compose(gripper, fingertip, PHYSICS[0])))
    stage = _compose(gripper, fingertip, "None")
    massive = [p.GetName() for p in _prims(stage) if p.GetName() in names and p.HasAPI(UsdPhysics.MassAPI)]
    assert not massive, f"{gripper} {fingertip}: under Physics = None these links carry a mass: {massive}"
