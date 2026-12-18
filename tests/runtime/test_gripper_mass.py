"""The grippers weigh what they should.

For each gripper, Stroke, Fingertip and Physics variant: compose the asset (no simulation)
and sum the mass of its rigid bodies. The total must be the CAD assembly's mass without the
coupling, which the asset does not model. Where the CAD falls short, measured or assumed
values replace it:

- 2F pads: the NBR overmold at 1230 kg/m3, the silicone at 1450 kg/m3 (the CAD gives them the aluminium's density);
- TSF-85 sensors at a weighed 28.79 g, TSF-140 sensors at Robotiq's 43.975 g (current version);
- Hand-E: weighed with Std tips (Stroke50, 39 g below the CAD) and Flat_Overmolded tips (Stroke100, 43 g below);
- Hand-E tips: Std, Flat_Overmolded and Extender weighed, Support and Bin_Picking from the CAD;
- Hand-E C10: the whole gripper with its stepped tips weighed (64 g below the CAD parts' sum), the stepped
  tip weighed; the extender at the manual's figure.

With the default variants the total must also equal the SimReady metadata ``mass``. Each body's
mass properties must be physically valid and the left and right bodies alike, and under
``Physics = "None"`` no body carries a mass.
The product sheets' weights include the coupling.
"""

from __future__ import annotations

import math

import pytest
from pxr import Sdf, Usd, UsdPhysics

from _scene import REPO

# kg, per gripper, Stroke variant ("" when the gripper has none) and Fingertip variant. Each gripper's first key holds
# its default Stroke and each first Fingertip is the default: the metadata check below relies on this order. Each is the
# CAD assembly's mass, read in the CAD tool, with the substitutions of the docstring; no CAD export is committed to
# re-derive them (issue #190).
EXPECTED_MASS = {
    ("Robotiq_2F_85", ""): {"Standard": 0.793077, "Tactile_TSF85": 0.815772},
    ("Robotiq_2F_140", ""): {
        "Flat_Overmolded": 0.891845, "Silicone": 0.889896, "V_Groove": 0.902559, "Tactile_TSF140": 0.914587,
    },
    ("Robotiq_Hand_E", "Stroke50"): {
        "Std": 0.92527, "Flat_Overmolded": 0.92719, "Support": 0.91973, "Extender": 0.95699, "Bin_Picking": 0.97619,
    },
    ("Robotiq_Hand_E", "Stroke100"): {
        "Std": 1.07355, "Flat_Overmolded": 1.07547, "Support": 1.06801, "Extender": 1.10527, "Bin_Picking": 1.12447,
    },
    ("Robotiq_Hand_E_C10", ""): {"Stepped": 1.58127, "Extender": 1.76149, "Flipped": 1.58127},
}
MASS_TOL = 1e-5  # kg: the rounding of the authored values
PHYSICS_2F = ("Physx_parallel_grip", "Physx_compliant", "Newton_parallel_grip", "Newton_compliant")
PHYSICS = {"Robotiq_2F_85": PHYSICS_2F, "Robotiq_2F_140": PHYSICS_2F,
           "Robotiq_Hand_E": ("PhysX", "Newton"), "Robotiq_Hand_E_C10": ("PhysX", "Newton")}
CASES = [(g, s, t, p) for (g, s), tips in EXPECTED_MASS.items() for t in tips for p in PHYSICS[g]]
TIP_CASES = [(g, s, t) for (g, s), tips in EXPECTED_MASS.items() for t in tips]
# Fingertip variants whose left and right tips are two different parts, not one mirrored or turned
ASYMMETRIC_TIPS = {"Bin_Picking"}


def _ids(cases: list) -> list[str]:
    return ["-".join(filter(None, c)) for c in cases]


def _compose(gripper: str, stroke: str, fingertip: str, physics: str) -> Usd.Stage:
    stage = Usd.Stage.CreateInMemory()
    prim = stage.DefinePrim("/Gripper")
    prim.GetReferences().AddReference(str(REPO / "grippers" / gripper / f"{gripper}.usda"))
    if stroke:
        prim.GetVariantSet("Stroke").SetVariantSelection(stroke)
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


@pytest.mark.parametrize(("gripper", "stroke", "fingertip", "physics"), CASES, ids=_ids(CASES))
def test_gripper_mass_matches_expected(simulation_app, gripper: str, stroke: str, fingertip: str, physics: str) -> None:
    stage = _compose(gripper, stroke, fingertip, physics)
    bodies = _bodies(stage)
    for name, body in bodies.items():
        _check_body(name, body)
        if name.startswith("left_") and not (name == "left_fingertip" and fingertip in ASYMMETRIC_TIPS):
            _check_pair(body, bodies["right_" + name[len("left_"):]])
    mass = sum(b.GetAttribute("physics:mass").Get() for b in bodies.values())
    expected = EXPECTED_MASS[(gripper, stroke)][fingertip]
    assert abs(mass - expected) < MASS_TOL, (
        f"{gripper} {stroke} {fingertip} {physics}: the bodies weigh {mass:.6f} kg, expected {expected:.6f} kg"
    )
    default = next(iter(EXPECTED_MASS[(gripper, stroke)]))
    if fingertip != default or (gripper, stroke) != next(k for k in EXPECTED_MASS if k[0] == gripper):
        return
    meta = Sdf.Layer.FindOrOpen(str(REPO / "grippers" / gripper / f"{gripper}.usda")).customLayerData
    assert abs(meta["SimReady_Metadata"]["mass"] - mass) < MASS_TOL, (
        f"{gripper}: SimReady_Metadata mass {meta['SimReady_Metadata']['mass']} kg, the bodies {mass:.6f} kg"
    )


@pytest.mark.parametrize(("gripper", "stroke", "fingertip"), TIP_CASES, ids=_ids(TIP_CASES))
def test_no_mass_without_physics(simulation_app, gripper: str, stroke: str, fingertip: str) -> None:
    names = set(_bodies(_compose(gripper, stroke, fingertip, PHYSICS[gripper][0])))
    stage = _compose(gripper, stroke, fingertip, "None")
    massive = [p.GetName() for p in _prims(stage) if p.GetName() in names and p.HasAPI(UsdPhysics.MassAPI)]
    assert not massive, f"{gripper} {stroke} {fingertip}: under Physics = None these links carry a mass: {massive}"
