#!/usr/bin/env python3
"""Generate the repetitive USD layers of the Robotiq Hand-E asset.

USD has no loops, so everything that repeats per fingertip / per side / per link is
written by this script from ONE list of fingertips and ONE set of constants. Adding a
fingertip means: bake its `parts/Robotiq_Hand_E_fingertip_<key>_{left,right}.usd`, add a
row to TIPS below, and re-run -- the variant payload, the variant entry in the root layer
and the PhysX collider are all derived from that row, so a tip cannot end up without a
collider.

Generated (all under grippers/Robotiq_Hand_E/):
  Robotiq_Hand_E.usda                       root asset (SimReady metadata is COMPUTED here)
  configuration/Robotiq_Hand_E_robot.usda   Isaac robot schema
  configuration/Robotiq_Hand_E_config_physics_physx.usda
  payloads/{base,geometries,instances,materials}.usda
  payloads/Robotiq_Hand_E_fingertip_<key>.usda          one per non-default tip
  payloads/Robotiq_Hand_E_fingertip_mount_inside.usda
  payloads/Robotiq_Hand_E_{body_mass,fingertip,kinematics,physx_common,physx}_physics.usda
  payloads/Robotiq_Hand_E_{newton_common,newton}_physics.usda

  payloads/Robotiq_Hand_E_s100.usda                     Stroke100 geometry (base, fingers, tip shift, opening)
  payloads/Robotiq_Hand_E_s100_fingertip_<key>.usda     Stroke100 grip-frame opening per non-default tip
  payloads/Robotiq_Hand_E_s100_{neutral,physx,newton}_physics.usda   Stroke100 physics deltas

Not generated: `parts/` (baked from the CAD; the Stroke100 ones by gen_hande_s100_parts.py) and `materials/`.

Usage (needs the `pxr` USD python bindings (e.g. `usd-core`), `numpy`, `scipy>=1.14` (quaternions with `scalar_first`)
and `trimesh`):
    python3 devel_helpers/gen_hande_layers.py
"""
import os

from pxr import Usd, UsdGeom, UsdPhysics

import mass_props as mp

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "grippers", "Robotiq_Hand_E")
N = "Robotiq_Hand_E"
R = f"/{N}/{N}"

# ---------------------------------------------------------------- single source of truth
# (key, variant name, description). The first row is the default tip: its geometry is
# authored in base.usda; every other row gets a payload that swaps it in.
TIPS = [
    ("std", "Std", "standard Hand-E fingertip"),
    ("flat_overmolded", "Flat_Overmolded", "flat rubber overmolded fingertip"),
    ("support", "Support", "finger support / adapter plate (the plate the rubber and V-groove tips mount on)"),
    ("extender", "Extender", "finger extender"),
    ("binpick", "Bin_Picking", "bin-picking fingertip"),
]
# Body links that carry a PhysX collider on their /Meshes/<name>/mesh_0.
BODY_LINKS = ["base_link", "left_finger", "right_finger"]

# ---- Max payload / external force vs fingertip Z offset (Hand-E spec sheet, Fig. 6-11) ----
# Source: the Hand-E (Aubo) instruction manual, "6. Specifications" page, section "Moment and force
# limits":
#   https://assets.robotiq.com/website-assets/support_documents/document/online/Hand-E_Aubo_InstructionManual_HTML5_20190501.zip/Hand-E_Aubo_InstructionManual_HTML5/Content/6.%20Specifications.htm
# A copy of the figure is kept in grippers/Robotiq_Hand_E/docs/Hand-E_max_payload_vs_z_offset.png
# (see grippers/Robotiq_Hand_E/docs/README.md).
# The recommended maximum force F applied at the fingertip (middle of the inner pad surface) falls
# with the Z offset of that point (measured from the housing face), and depends on how the finger is
# mounted: "blue" = 2 x M3 directly on the rack, "red" = on a fingertip holder (2 x M3), "yellow" =
# 3 x M3 directly on the rack. Breakpoints (Z offset mm, N) were READ OFF the published figure
# (+-5 mm / +-5 N); the 100 N plateau, which is where every shipped tip sits, is exact.
FORCE_CAP = 100.0  # N, plateau of the spec-sheet graph
CURVES = {
    "blue": [(70, 100.0), (88, 69.0), (107, 46.0), (137, 22.0), (167, 8.0), (187, 0.0)],
    "red": [(70, 100.0), (88, 69.0), (104, 0.0)],
    "yellow": [(115, 100.0), (157, 57.0), (207, 45.0), (300, 20.0), (400, 0.0)],
}
# How each fingertip is mounted -> which curve limits it (confirmed by Robotiq).
TIP_MOUNT = {"std": "blue", "flat_overmolded": "blue", "support": "red", "extender": "red", "binpick": "yellow"}
HOUSING_FACE_Z = 0.0861  # m, housing face = CAD y = 0 (flange + 86.1 mm): the origin of the Z offset


def tip_z_offset(key):
    """Z offset (mm) of the fingertip's end from the housing face, from the baked CAD part."""
    st = Usd.Stage.Open(os.path.join(ROOT, "parts", f"{N}_fingertip_{key}_left.usd"))
    pts = UsdGeom.Mesh(st.GetPrimAtPath("/World/mesh_0")).GetPointsAttr().Get()
    return (max(p[2] for p in pts) - HOUSING_FACE_Z) * 1000.0


# ---- Finger drive ----
# Only left_finger_joint is driven; right_finger_joint follows it through a rigid coupling (PhysX mimic /
# Newton joint equality), so the left drive force is SHARED between the two fingers: each pad presses
# on the object with half of it (measured live: a 130 N drive cap gave ~65 N per pad). The force at the
# pad is the spec-sheet value plus EXTRA_TIP_FORCE_FOR_SIM (below), so the drive cap is twice that.
DRIVE_TO_PAD = 2.0
# The drive is a position spring toward the closed target: force = stiffness x remaining stroke, clipped
# at the cap. With the old 5000 N/m an object leaving ~10 mm of stroke only got ~50 N and the cap was
# never reached. 50000 N/m saturates the cap for any object wider than a few mm, so a fully closed
# command always applies the cap force. Damping 200 keeps it overdamped for a ~40 g finger + tip.
DRIVE_STIFFNESS = 50000.0  # N/m
DRIVE_DAMPING = 200.0      # N.s/m


def tip_drive_force(key):
    return tip_max_force(key) * DRIVE_TO_PAD


# Extra force (N at each pad) added on top of the spec-sheet curve value of EVERY tip, for the simulation only:
# it brings the default tip up to the datasheet's maximum grip force. A deliberate choice for the runtime
# lift test, above the payload graph's recommended fingertip limit.
EXTRA_TIP_FORCE_FOR_SIM = 30.0


def tip_max_force(key):
    """Max force (N) at each pad: the spec-sheet curve of the tip's mounting at its Z offset, plus
    EXTRA_TIP_FORCE_FOR_SIM."""
    return round(_spec_tip_force(key) + EXTRA_TIP_FORCE_FOR_SIM, 1)


def _spec_tip_force(key):
    """Max force (N) the spec-sheet curve of the tip's mounting allows at its Z offset."""
    z, pts = tip_z_offset(key), CURVES[TIP_MOUNT[key]]
    if z <= pts[0][0]:
        return min(FORCE_CAP, pts[0][1])
    for (z0, f0), (z1, f1) in zip(pts, pts[1:]):
        if z <= z1:
            return round(f0 + (f1 - f0) * (z - z0) / (z1 - z0), 1)
    return 0.0


def tip_hulls(key, side):
    """Number of collision pieces baked for a fingertip part (see gen_hande_fingertip_colliders.py)."""
    st = Usd.Stage.Open(os.path.join(ROOT, "parts", f"{N}_fingertip_{key}_{side}_collision.usd"))
    return len(st.GetPrimAtPath("/World").GetChildren())


INSIDE_OFFSET = 0.009  # m, Inside screw-hole row vs Outside (rows at 31 mm / 22 mm from the centre)
STROKE = 0.025  # m, travel of each finger
# Link mass properties from the CAD assemblies (gripper alone, no coupling; fingers open), in the gripper frame.
# base_link: everything but the fingers. Finger: the steel rack, with the two screws and the dowel pin that hold the tip.
# LEFT finger; the right one is it turned 180 deg about Z.
BASE_CAD = dict(mass=0.824681, com=(0.000252, 4.5e-05, 0.045648), diag=(0.000433929, 0.000935003, 0.000971554),
            axes=(0.002146, 0.711769, 0.004282, -0.702397))
STUB = dict(mass=0.049617, com=(-0.014135, -0.014266, 0.092342), diag=(1.53872e-06, 7.54002e-06, 8.06036e-06),
            axes=(0.506663, 0.492847, -0.511722, -0.488401))
BASE_100_CAD = dict(mass=0.912136, com=(0.00024, 3e-05, 0.050102), diag=(0.000612714, 0.00103379, 0.00123894),
                axes=(0.000695, -0.711817, -0.00164, 0.702363))
STUB_100 = dict(mass=0.082013, com=(-0.014293, -0.027338, 0.092241), diag=(2.43257e-06, 3.24677e-05, 3.32028e-05),
                axes=(0.505199, 0.494692, -0.502221, -0.497823))
# Fingertip mass (kg) per tip: weighed (Std, Flat_Overmolded, Extender) or from the CAD (Support, Bin_Picking: 17-4 PH
# stainless steel, 45.6 and 45.7 g for its two parts, here their mean). CoM and inertia: the tip mesh at uniform density.
TIP_MASS = {"std": 0.02019, "flat_overmolded": 0.02115, "support": 0.01742, "extender": 0.03605, "binpick": 0.04565}
# Gripper weighed with a tip pair, no coupling (kg): the base takes the rest, with the CAD's centre of mass and its inertia
# scaled by the same ratio (the CAD base is 39 g heavier on Stroke50, 43 g on Stroke100).
WEIGHED = {"s50": (0.92527, "std"), "s100": (1.07547, "flat_overmolded")}


def weighed_base(cad, stub, stroke):
    total, tip = WEIGHED[stroke]
    mass = round(total - 2 * (stub["mass"] + TIP_MASS[tip]), 6)
    return dict(cad, mass=mass, diag=tuple(float(f"{d * mass / cad['mass']:.6g}") for d in cad["diag"]))


TIP_NAME = {k: v for k, v, _ in TIPS}
BASE = weighed_base(BASE_CAD, STUB, "s50")
BASE_100 = weighed_base(BASE_100_CAD, STUB_100, "s100")
QCODE = "Q1340324"  # Wikidata Q-code SimReady SR.003 requires; same gripper concept as the 2F-85 / 2F-140
GRIP_FRAME_Z = 0.13  # m, provisional TCP between the pads
PAD_WIDTH = 0.0198  # m, fingertip pad width along X (GR.003 grip-line length), Std tips
# Pad-to-pad opening (m) of the non-default fingertips (Outside mount), measured on the composed mesh in the top
# 10 mm of the tip. Support/Extender end below the grip_frame, so their value is at the tip's own top.
TIP_OPENING = {"flat_overmolded": 0.0491, "support": 0.0378, "extender": 0.0316, "binpick": 0.0486}
MAX_OPENING = 0.050  # m, pad-to-pad at full open (Std tips, Outside mount; = 2 x STROKE)


def tip_body(key, side, shift=0.0):
    """Mass properties of a fingertip part, its CoM moved `shift` m outward (the Stroke100 fingers open further)."""
    d = mp.body(os.path.join(ROOT, "parts", f"{N}_fingertip_{key}_{side}.usd"), TIP_MASS[key])
    out = -1 if side == "left" else 1
    return dict(d, com=(d["com"][0], d["com"][1] + out * shift, d["com"][2]))


def tip_mass_variants(shift=0.0, com_only=False):
    """The root prim's over, with a Fingertip variant per tip authoring its fingertip bodies' mass attributes (only the
    CoM with `com_only`). In variants, as a local opinion would beat every variant's; the default selection serves
    the configuration path, which never composes the root layer (whose selection is stronger)."""
    out = ""
    for key, variant, _ in TIPS:
        overs = ""
        for side in ("left", "right"):
            d = tip_body(key, side, shift)
            attrs = (f'                    point3f physics:centerOfMass = {mp.fmt3(d["com"])}' if com_only
                     else mp.mass_attrs(d, 20))
            schema = "" if com_only else ' (\n                    prepend apiSchemas = ["PhysicsMassAPI"]\n                )'
            overs += f'''                over "{side}_fingertip"{schema}
                {{
{attrs}
                }}

'''
        out += f'''        "{variant}" {{
            over "{N}"
            {{
{overs.rstrip()}
            }}
        }}
'''
    return f'''    variantSet "Fingertip" = {{
{out.rstrip()}
    }}'''


# The root prim's over in a layer that carries tip_mass_variants: its default Fingertip selection.
TIP_SELECTION = f'''over "{N}" (
    variants = {{
        string Fingertip = "{TIPS[0][1]}"
    }}
    prepend variantSets = ["Fingertip"]
)'''


def w(path, txt):
    with open(os.path.join(ROOT, path), "w") as f:
        f.write(txt)


HDR = "#usda 1.0\n"
IDQ = "(1, 0, 0, 0)"

# ---------------------------------------------------------------- base.usda & layout slots
def _link(name, mesh, extra=""):
    return f'''        def Xform "{name}" (
            kind = "group"
        )
        {{
            def Xform "visuals" (
                instanceable = true
                kind = "subcomponent"
                prepend references = </Meshes/{mesh}>
            )
            {{
            }}
{extra}        }}

'''


def gen_base():
    grip = f'''
            # Tool center point (grasp frame) on the gripper centerline, between the
            # fingertip pads. Refined against the pads during validation.
            def Xform "grip_frame"
            {{
                double3 xformOp:translate = (0, 0, {GRIP_FRAME_Z})
                uniform token[] xformOpOrder = ["xformOp:translate"]

                # FET028 gripper site. grip_line is the tube axis (X, GR.003): its length is the pad width, and the
                # closure is forward x grip_line (Y). The benchmark's own hints draw it pad-to-pad; see NVIDIA/simready-foundation#42.
                custom token simready:attactment:socketType = "Gripper"
                float gripper_maxOpening = {MAX_OPENING:g}
                float gripper_maxPayload = 7.0

                def BasisCurves "gripper_forward_axis"
                {{
                    point3f[] points = [(0, 0, 0), (0, 0, 0.05)]
                    float3[] extent = [(0, 0, 0), (0, 0, 0.05)]
                    int[] curveVertexCounts = [2]
                    uniform token type = "linear"
                    uniform token purpose = "guide"
                }}

                def BasisCurves "gripper_grip_line"
                {{
                    point3f[] points = [({-PAD_WIDTH / 2:g}, 0, 0), ({PAD_WIDTH / 2:g}, 0, 0)]
                    float3[] extent = [({-PAD_WIDTH / 2:g}, 0, 0), ({PAD_WIDTH / 2:g}, 0, 0)]
                    int[] curveVertexCounts = [2]
                    uniform token type = "linear"
                    uniform token purpose = "guide"
                }}
            }}
'''
    default = TIPS[0][0]
    tipgrp = lambda side: f'''    def Xform "fingertip_{side}" (
        kind = "group"
    )
    {{
        double3 xformOp:translate = (0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Xform "tip_{default}" (
            prepend references = @../parts/{N}_fingertip_{default}_{side}.usd@
        )
        {{
            # Collision pieces (convex, purpose=guide): the tip's colliders; see gen_hande_fingertip_colliders.py.
            def Xform "collision" (
                prepend references = @../parts/{N}_fingertip_{default}_{side}_collision.usd@
            )
            {{
            }}
        }}
    }}
'''
    w("payloads/base.usda", HDR + f'''(
    # Kinematic body tree + geometry for the Robotiq Hand-E. Same layout as the 2F-140:
    # the visible body links live under /{N}/{N}, and the geometry is referenced from the
    # invisible /Meshes scope (one part per link). The per-link CAD parts are baked into
    # the final Isaac frame (approach +Z, fingers close along Y, base flange at z=0), so
    # every link Xform is identity.
    customLayerData = {{
        dictionary omni_layer = {{
            string authoring_layer = "./base.usda"
        }}
    }}
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @./geometries.usda@,
        @./instances.usda@
    ]
    upAxis = "Z"
)

def Xform "{N}" (
    kind = "assembly"
)
{{
    def Xform "{N}" (
        kind = "assembly"
    )
    {{
        # DISP.001: every renderable GPrim must resolve a display color.
        color3f[] primvars:displayColor = [(0.1, 0.1, 0.1)]
        quatd xformOp:orient = {IDQ}
        double3 xformOp:scale = (1, 1, 1)
        double3 xformOp:translate = (0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]

''' + _link("base_link", "base_link", grip) + _link("left_finger", "left_finger") + _link("right_finger", "right_finger")
      + _link("left_fingertip", "fingertip_left") + _link("right_fingertip", "fingertip_right").rstrip("\n") + f'''
    }}
}}

def Scope "Meshes"
{{
    token visibility = "invisible"

    def Xform "base_link" (
        prepend references = @../parts/{N}_base.usd@
    )
    {{
    }}

    def Xform "left_finger" (
        prepend references = @../parts/{N}_finger_left.usd@
    )
    {{
    }}

    def Xform "right_finger" (
        prepend references = @../parts/{N}_finger_right.usd@
    )
    {{
    }}

    # Fingertip geometry groups. The active tip child is chosen by the "Fingertip"
    # variantSet ("tip_{default}" is the default, authored here; the other variants
    # deactivate it and add their own tip child). The group's translate is the
    # "FingertipMount" variantSet's hook: Outside (default, 0) / Inside (tip moved one hole
    # row towards the gripper centerline).
{tipgrp("left")}
{tipgrp("right")}}}
''')
    w("payloads/geometries.usda", HDR + '''# Canonical SimReady "geometries" layer (ISA.001 layout slot). The render/collision
# geometry is authored as the invisible `/Meshes` scope inside ./base.usda; this layer
# is intentionally empty so it does not alter that authoring.
(
    metersPerUnit = 1
    upAxis = "Z"
)
''')
    w("payloads/instances.usda", HDR + '''# Canonical SimReady "instances" layer (ISA.001 layout slot). Instancing is authored
# inline in ./base.usda (each link's `visuals` child is instanceable); this layer is
# intentionally empty of overrides.
(
    metersPerUnit = 1
    upAxis = "Z"
)
''')
    w("payloads/materials.usda", HDR + '''# Canonical SimReady "materials" payload layer: sublayers the shared material library.
(
    defaultPrim = "World"
    metersPerUnit = 1
    subLayers = [
        @../materials/materials.usda@
    ]
    upAxis = "Z"
)
''')


# ---------------------------------------------------------------- variant payloads
def gen_tip_payloads():
    default = TIPS[0][0]
    for key, var, desc in TIPS[1:]:
        t = ""
        for side in ("left", "right"):
            t += f'''    over "fingertip_{side}"
    {{
        over "tip_{default}" (
            active = false
        )
        {{
        }}

        def Xform "tip_{key}" (
            instanceable = false
            kind = "subcomponent"
            prepend references = @../parts/{N}_fingertip_{key}_{side}.usd@
        )
        {{
            def Xform "collision" (
                prepend references = @../parts/{N}_fingertip_{key}_{side}_collision.usd@
            )
            {{
            }}
        }}
    }}

'''
        w(f"payloads/{N}_fingertip_{key}.usda", HDR + f'''(
    # "{var}" fingertip variant: deactivate the default tip and reference the {desc}
    # parts (baked into the Isaac frame at the OUTSIDE hole row). Its collider is authored
    # (inert) in {N}_physx_common_physics.usda, so it composes only under a PhysX Physics
    # variant, and its mass properties in {N}_fingertip_physics.usda, only under a Physics variant.
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @./base.usda@
    ]
    upAxis = "Z"
)

over "Meshes"
{{
{t.rstrip()}
}}

over "{N}"
{{
    over "{N}"
    {{
        over "base_link"
        {{
            over "grip_frame"
            {{
                float gripper_maxOpening = {TIP_OPENING[key]:g}
            }}
        }}

        over "Joints"
        {{
            over "left_finger_joint"
            {{
                float drive:linear:physics:maxForce = {tip_drive_force(key):g}
            }}
        }}
    }}
}}
''')
    mm = INSIDE_OFFSET * 1000
    w(f"payloads/{N}_fingertip_mount_inside.usda", HDR + f'''(
    # "Inside" FingertipMount variant: the fingertips are screwed to the inner hole row of
    # the finger instead of the outer one -- {mm:g} mm towards the gripper centerline. The left
    # fingertip moves +Y, the right one -Y; geometry and tip collider both follow (the
    # collider is part of the instanced fingertip geometry). The tip rigid body's centre of
    # mass is not shifted ({mm:g} mm on a {min(TIP_MASS.values()) * 1000:.0f} to {max(TIP_MASS.values()) * 1000:.0f} g body).
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @./base.usda@
    ]
    upAxis = "Z"
)

over "Meshes"
{{
    over "fingertip_left"
    {{
        double3 xformOp:translate = (0, {INSIDE_OFFSET:g}, 0)
    }}

    over "fingertip_right"
    {{
        double3 xformOp:translate = (0, {-INSIDE_OFFSET:g}, 0)
    }}
}}
''')


# ---------------------------------------------------------------- physics layers
def gen_body_mass():
    def link(name, d, note=""):
        return f'''        {note}over "{name}" (
            prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
        )
        {{
{mp.mass_attrs(d, 12)}
        }}
'''
    note = "# left_finger turned 180 deg about Z.\n        "
    right_finger = link("right_finger", mp.turned_z180(STUB), note).rstrip()
    w(f"payloads/{N}_body_mass_physics.usda", HDR + f'''(
    # Shared rigid-body mass for the three Hand-E body links (base + two sliding finger
    # stubs). Engine-neutral (UsdPhysics only), sublayered by the PhysX variant.
    #
    # Every body link carries its collider in the shared invisible /Meshes scope, so PhysX
    # cannot auto-compute mass -- it is authored explicitly. Centre of mass and inertia come from
    # the CAD assembly (gripper alone, no coupling); the base's mass brings the gripper with its
    # {TIP_NAME[WEIGHED["s50"][1]]} tips to the weighed {WEIGHED["s50"][0] * 1000:.2f} g, its inertia scaled with it.
    # The finger is the steel rack with the screws and dowel pin that hold the tip.
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    upAxis = "Z"
)

over "{N}"
{{
    over "{N}"
    {{
{link("base_link", BASE)}
{link("left_finger", STUB)}
{right_finger}
    }}
}}
''')


def gen_fingertip_physics():
    def tip(side):
        return f'''        over "{side}_fingertip" (
            prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
            kind = "group"
        )
        {{
            def PhysicsFixedJoint "FixedJoint"
            {{
                rel physics:body0 = <{R}/{side}_finger>
                rel physics:body1 = <{R}/{side}_fingertip>
                float physics:breakForce = 3.4028235e38
                float physics:breakTorque = 3.4028235e38
                point3f physics:localPos0 = (0, 0, 0)
                point3f physics:localPos1 = (0, 0, 0)
                quatf physics:localRot0 = {IDQ}
                quatf physics:localRot1 = {IDQ}
            }}
        }}
'''
    w(f"payloads/{N}_fingertip_physics.usda", HDR + f'''(
    # Engine-neutral fingertip physics for the Hand-E (UsdPhysics only): the screwed-on
    # fingertip rigid bodies and their PhysicsFixedJoints (welded to the finger stub, rigid
    # like a screw). Sublayered by every Physics variant.
    #
    # The tip bodies' mass, CoM and inertia, per Fingertip variant: TIP_MASS in the generator, CoM and inertia from
    # the tip's mesh at uniform density. This layer only composes under a Physics variant, never under Physics = "None".
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @./base.usda@
    ]
    upAxis = "Z"
)

{TIP_SELECTION}
{{
    over "{N}"
    {{
{tip("left")}
{tip("right")}    }}

{tip_mass_variants()}
}}
''')


def gen_kinematics():
    def joint(name, rot):
        side = name.split("_")[0]
        return f'''            def PhysicsPrismaticJoint "{name}" (
                prepend apiSchemas = ["PhysicsJointStateAPI:linear"]
            )
            {{
                uniform token physics:axis = "Y"
                rel physics:body0 = <{R}/base_link>
                rel physics:body1 = <{R}/{side}_finger>
                point3f physics:localPos0 = (0, 0, 0)
                point3f physics:localPos1 = (0, 0, 0)
                quatf physics:localRot0 = {rot}
                quatf physics:localRot1 = {rot}
                float physics:lowerLimit = 0
                float physics:upperLimit = {STROKE:g}
                float state:linear:physics:position = 0
                float state:linear:physics:velocity = 0
            }}
'''
    w(f"payloads/{N}_kinematics_physics.usda", HDR + f'''(
    defaultPrim = "{N}"
    doc = """Shared, engine-NEUTRAL kinematic tree for the Robotiq Hand-E.

Two prismatic joints (base_link -> left_finger / right_finger), each with a {STROKE * 1000:g} mm
stroke ({2 * STROKE * 1000:g} mm total opening). Link frames are identity/world, so the joint frames
are the world origin. The left joint axis is +Y (closing = +position). The right joint
frame is turned 180 deg about Z so its +Y axis points -Y: closing is also +position on
both joints and the mimic coupling is a plain gearing.

Neutrality rule (SimReady RV.011): only UsdPhysics + PhysicsJointStateAPI here -- no
Physx*/Mjc*/Newton* schemas, no drives/mimics/armature.
GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
"""
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "{N}"
{{
    def Xform "{N}"
    {{
        def Scope "Joints"
        {{
{joint("left_finger_joint", IDQ)}
{joint("right_finger_joint", "(0, 0, 0, 1)").rstrip()}
        }}
    }}
}}
''')


COLLIDER_APIS = ["PhysicsCollisionAPI", "PhysxCollisionAPI", "PhysicsMeshCollisionAPI", "PhysxConvexHullCollisionAPI"]


GRIP_FRICTION = 1.0  # fingertip pad friction (static = dynamic), PhysX and Newton; PhysX combine mode "max", see gen_physx_common


def _usd_list(names):
    """['A', 'B'] -> '["A", "B"]' (a USDA string array)."""
    return "[" + ", ".join(f'"{n}"' for n in names) + "]"


def _px_block(i, name, material=None):
    """`over` block putting the PhysX convex-hull collider on <name>; with ``material`` (a prim path) the
    physics material is bound to it too (the fingertip pads)."""
    apis = COLLIDER_APIS + (["MaterialBindingAPI"] if material else [])
    binding = f"\n{i}    rel material:binding:physics = <{material}>" if material else ""
    return f'''{i}over "{name}" (
{i}    prepend apiSchemas = {_usd_list(apis)}
{i})
{i}{{
{i}    uniform token physics:approximation = "convexHull"
{i}    bool physics:collisionEnabled = 1{binding}
{i}}}
'''


def _collider(name, depth=1):
    """`over` block putting the convex-hull collider on <name>/mesh_0 (name may be a nested path)."""
    ind = "    "
    parts = name.split("/")
    out = ""
    for i, p in enumerate(parts):
        out += f'{ind * (depth + i)}over "{p}"\n{ind * (depth + i)}{{\n'
    out += _px_block(ind * (depth + len(parts)), "mesh_0")
    for i in reversed(range(len(parts))):
        out += f"{ind * (depth + i)}}}\n"
    return out


def _tip_hull_blocks(block, depth=1):
    """For every side / tip: `over fingertip_<side>/tip_<key>/collision` with one `block(indent, "hull_<i>")` per
    baked collision piece (each wrapper prim written once)."""
    ind = "    "
    out = ""
    for s in ("left", "right"):
        out += f'{ind * depth}over "fingertip_{s}"\n{ind * depth}{{\n'
        tips = []
        for k, _, _ in TIPS:
            d = depth + 1
            blk = f'{ind * d}over "tip_{k}"\n{ind * d}{{\n{ind * (d + 1)}over "collision"\n{ind * (d + 1)}{{\n'
            blk += "\n".join(block(ind * (d + 2), f"hull_{h}") for h in range(tip_hulls(k, s)))
            blk += f'{ind * (d + 1)}}}\n{ind * d}}}\n'
            tips.append(blk)
        out += "\n".join(tips) + f'{ind * depth}}}\n\n'
    return out


def gen_physx_common():
    colliders = "".join(_collider(l) + "\n" for l in BODY_LINKS)
    colliders += "    # Tip colliders for every Fingertip variant (derived from TIPS; authored here, not in the\n"
    colliders += '    # variant payloads, so no tip collider ever composes under Physics = "None").\n'
    colliders += _tip_hull_blocks(lambda i, name: _px_block(i, name, GRIP_MATERIAL))  # the pads carry the friction material
    w(f"payloads/{N}_physx_common_physics.usda", HDR + f'''(
    # PhysX-only physics for the Hand-E: the articulation root + root_joint (fixed base), the
    # collision-group plumbing, and every PhysX convex-hull collider -- the body-link
    # colliders and the tip collider of each Fingertip variant. Everything here carries
    # Physx* schemas. Only the tip collider of the selected "Fingertip" variant exists in the
    # composed stage; the other tip overs are inert. None of this composes under
    # Physics = "None".
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @./base.usda@
    ]
    upAxis = "Z"
)

def Xform "{N}" (
    kind = "assembly"
)
{{
    over Xform "{N}" (
        prepend apiSchemas = ["PhysicsArticulationRootAPI", "PhysxArticulationAPI"]
        kind = "assembly"
    )
    {{
        bool physxArticulation:enabledSelfCollisions = 0

        # Root/mount joint pinning the gripper base to the world (fixed base).
        def PhysicsFixedJoint "root_joint"
        {{
            rel physics:body1 = <{R}/base_link>
            point3f physics:localPos0 = (0, 0, 0)
            point3f physics:localPos1 = (0, 0, 0)
            quatf physics:localRot0 = {IDQ}
            quatf physics:localRot1 = {IDQ}
        }}

        # Fingertip pad friction (PhysX): static = dynamic {GRIP_FRICTION:g}; combine mode "max" so it holds
        # against any object whose own material is softer (the default "average" would drag it down).
        # Bound to every tip collider below. The Newton variants author their own pad material.
        def Scope "Physics"
        {{
            def Material "GripMaterial" (
                prepend apiSchemas = ["PhysicsMaterialAPI", "PhysxMaterialAPI"]
            )
            {{
                float physics:dynamicFriction = {GRIP_FRICTION:g}
                float physics:staticFriction = {GRIP_FRICTION:g}
                float physics:restitution = 0
                token physxMaterial:frictionCombineMode = "max"
            }}
        }}
    }}
}}

# Collision-group plumbing: keep the shared /Meshes colliders from colliding with the
# articulation-body copies (same pattern as the 2F-85 / 2F-140).
over "Meshes"
{{
    def PhysicsCollisionGroup "CollisionGroup"
    {{
        rel collection:colliders:includes = </Meshes>
        rel physics:filteredGroups
    }}

    def PhysicsCollisionGroup "CollisionGroup_01"
    {{
        rel collection:colliders:includes = </{N}>
        rel physics:filteredGroups = </Meshes/CollisionGroup>
    }}

{colliders.rstrip()}
}}
''')


def gen_physx():
    w(f"payloads/{N}_physx_physics.usda", HDR + f'''(
    # PhysX variant of the Hand-E: left_finger_joint is the single driven DOF (linear position
    # drive); right_finger_joint mimics it (rigid, gearing -1 against the mirrored joint
    # frame -> both fingers close symmetrically). Shared neutral joint frames/limits live in
    # ./{N}_kinematics_physics.usda (sublayered below).
    #
    # Drive: maxJointVelocity 0.15 m/s = 150 mm/s, the upper end of the datasheet's finger speed (20 to 150 mm/s,
    # Hand-E Specifications table). Stiffness {DRIVE_STIFFNESS:g} N/m saturates the cap for
    # any object, damping {DRIVE_DAMPING:g}; both were checked live on PhysX and on Newton.
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    upAxis = "Z"
    subLayers = [
        @./{N}_physx_common_physics.usda@,
        @./{N}_kinematics_physics.usda@,
        @./{N}_body_mass_physics.usda@,
        @./{N}_fingertip_physics.usda@
    ]
)

def Xform "{N}" (
    kind = "assembly"
)
{{
    over Xform "{N}" (
        kind = "assembly"
    )
    {{
        int physxArticulation:solverPositionIterationCount = 64

        over "Joints"
        {{
            over "left_finger_joint" (
                prepend apiSchemas = ["PhysxJointAPI", "PhysicsDriveAPI:linear"]
            )
            {{
                float drive:linear:physics:damping = {DRIVE_DAMPING:g}
                float drive:linear:physics:maxForce = {tip_drive_force(TIPS[0][0]):g}
                float drive:linear:physics:stiffness = {DRIVE_STIFFNESS:g}
                float drive:linear:physics:targetPosition = 0
                float drive:linear:physics:targetVelocity = 0
                float physxJoint:armature = 0.001
                float physxJoint:maxJointVelocity = 0.15
            }}

            over "right_finger_joint" (
                prepend apiSchemas = ["PhysxJointAPI", "PhysxMimicJointAPI:rotX"]
            )
            {{
                float physxJoint:armature = 0.001
                float physxJoint:maxJointVelocity = 10000
                float physxMimicJoint:rotX:dampingRatio = 0
                float physxMimicJoint:rotX:gearing = -1
                float physxMimicJoint:rotX:naturalFrequency = 0
                rel physxMimicJoint:rotX:referenceJoint = <{R}/Joints/left_finger_joint>
            }}
        }}
    }}
}}
''')


# ---------------------------------------------------------------- Newton (MuJoCo-Warp)
NEWTON_COLLIDER_APIS = '["PhysicsCollisionAPI", "NewtonCollisionAPI", "PhysicsMeshCollisionAPI", "NewtonMeshCollisionAPI"]'
GRIP_MATERIAL = f"{R}/Physics/GripMaterial"
SOLIMP = "[0.95, 0.99, 0.001, 0.5, 2]"


def _newton_over(path, body, depth=1):
    """`over` chain `path` ending in an `over "mesh_0"` whose collider block is `body`."""
    ind = "    "
    parts = path.split("/")
    out = ""
    for i, p in enumerate(parts):
        out += f'{ind * (depth + i)}over "{p}"\n{ind * (depth + i)}{{\n'
    d = depth + len(parts)
    out += body(ind * d, "mesh_0")
    for i in reversed(range(len(parts))):
        out += f"{ind * (depth + i)}}}\n"
    return out


def gen_newton_common():
    link = lambda i, name: f'''{i}over "{name}" (
{i}    prepend apiSchemas = {NEWTON_COLLIDER_APIS}
{i})
{i}{{
{i}    uniform token physics:approximation = "convexHull"
{i}    bool physics:collisionEnabled = 1
{i}    float newton:contactGap = 0
{i}}}
'''
    tip = lambda i, name: f'''{i}over "{name}" (
{i}    prepend apiSchemas = {NEWTON_COLLIDER_APIS[:-1]}, "MaterialBindingAPI"]
{i})
{i}{{
{i}    uniform token physics:approximation = "convexHull"
{i}    bool physics:collisionEnabled = 1
{i}    rel material:binding:physics = <{GRIP_MATERIAL}>
{i}    float newton:contactGap = 0
{i}}}
'''
    cols = "\n".join(_newton_over(l, link) for l in BODY_LINKS) + "\n"
    cols += "    # Tip colliders for every Fingertip variant (derived from TIPS); only the one the\n"
    cols += "    # Fingertip variant activates composes. Fingertips carry the grip-pad friction material.\n"
    cols += _tip_hull_blocks(tip)
    w(f"payloads/{N}_newton_common_physics.usda", HDR + f'''(
    defaultPrim = "{N}"
    doc = """Shared Newton-pure physics for the Robotiq Hand-E: the grip-pad friction material
and the per-mesh convex-hull colliders (+ pad material binding on every fingertip).
Sublayered by the Newton variant payload, which adds the Mjc* solver tuning on top (this
layer is Newton-pure: only UsdPhysics + Newton* schemas, no Physx*/Mjc*, RV.011).

Link mass / CoM / inertia come from the shared ./{N}_body_mass_physics.usda and the
fingertip bodies + welds from ./{N}_fingertip_physics.usda (both engine-neutral, shared with
the PhysX variant), not re-authored here.
GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
"""
    metersPerUnit = 1
    upAxis = "Z"
)

over "{N}"
{{
    over "{N}"
    {{
        # Fingertip pad friction. The Newton variant adds MjcMaterialAPI.
        def Scope "Physics"
        {{
            def Material "GripMaterial" (
                prepend apiSchemas = ["PhysicsMaterialAPI", "NewtonMaterialAPI"]
            )
            {{
                float physics:dynamicFriction = {GRIP_FRICTION:g}
                float physics:staticFriction = {GRIP_FRICTION:g}
                float newton:rollingFriction = 0.0001
                float newton:torsionalFriction = 0.005
                # Negative = skip Newton's kf friction mapping (an elliptic cone is on by default
                # in the scene layer). Relies on the MuJoCo solver in Newton 1.5/1.6, not a documented
                # API, and must not be loaded by other Newton solvers. See GRIPPER_SIMULATION_GUIDE.md 5.3.
                float newton:contactFrictionGain = -1000000000
            }}
        }}
    }}
}}

# Convex-hull colliders cooked from the shared visual CAD meshes (the baked mesh_0 in /Meshes).
over "Meshes"
{{
{cols.rstrip()}
}}
''')


TIP_SOLREF = "[0.002, 2]"  # Newton fingertip contact solref [timeconst, dampratio]: stiffer than the body links'


def gen_newton():
    link_mjc = lambda i, name: f'''{i}over "{name}" (
{i}    prepend apiSchemas = ["MjcCollisionAPI"]
{i})
{i}{{
{i}    uniform int mjc:group = 2
{i}}}
'''
    base_mjc = lambda i, name: f'''{i}over "{name}" (
{i}    prepend apiSchemas = ["MjcCollisionAPI"]
{i})
{i}{{
{i}    uniform int mjc:condim = 3
{i}    uniform double mjc:gap = 0
{i}    uniform int mjc:group = 2
{i}    uniform double mjc:margin = 0
{i}    uniform int mjc:priority = 1
{i}    uniform double[] mjc:solimp = {SOLIMP}
{i}    uniform double mjc:solmix = 1
{i}    uniform double[] mjc:solref = [0.004, 2]
{i}}}
'''
    tip_mjc = lambda i, name: f'''{i}over "{name}" (
{i}    prepend apiSchemas = ["MjcCollisionAPI"]
{i})
{i}{{
{i}    uniform int mjc:group = 3
{i}    uniform int mjc:priority = 1
{i}    uniform double[] mjc:solimp = {SOLIMP}
{i}    uniform double[] mjc:solref = {TIP_SOLREF}
{i}}}
'''
    cols = _newton_over("base_link", base_mjc) + "\n"
    cols += "\n".join(_newton_over(l, link_mjc) for l in BODY_LINKS[1:]) + "\n"
    cols += _tip_hull_blocks(tip_mjc)
    w(f"payloads/{N}_newton_physics.usda", HDR + f'''(
    defaultPrim = "{N}"
    doc = """Newton (MuJoCo-Warp) variant of the Robotiq Hand-E.

The Hand-E has no linkage: two sliding fingers on prismatic joints. left_finger_joint is the
single driven DOF (linear drive); right_finger_joint follows it through a stiff MuJoCo joint
equality (MjcEqualityJointAPI: right = left, both joints close with +position -- see the
kinematics layer). Same fixed-base root_joint + articulation root as the
PhysX variant.

Layers: the Newton-pure colliders / pad material (./{N}_newton_common_physics.usda), the
shared link masses (./{N}_body_mass_physics.usda), the engine-neutral fingertip bodies +
welds (./{N}_fingertip_physics.usda) and the neutral joint frames/limits
(./{N}_kinematics_physics.usda). This layer adds the Mjc* solver tuning for both. Drive gains
and MuJoCo tuning are initial values that need live Newton tuning.

RV.011: Newton + Mjc schemas only -- no Physx* runtime data here.
GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand."""
    metersPerUnit = 1
    subLayers = [
        @./{N}_newton_common_physics.usda@,
        @./{N}_body_mass_physics.usda@,
        @./{N}_fingertip_physics.usda@,
        @./{N}_kinematics_physics.usda@,
        @./base.usda@
    ]
    upAxis = "Z"
)

over "{N}"
{{
    over "{N}" (
        prepend apiSchemas = ["PhysicsArticulationRootAPI", "NewtonArticulationRootAPI"]
    )
    {{
        # Same as the PhysX variant's physxArticulation:enabledSelfCollisions = 0: no
        # collisions between the gripper's own bodies (the L-shaped fingertips of the two
        # fingers would otherwise block full closure).
        bool newton:selfCollisionEnabled = 0

        # World-pinned root joint (fixed base). Same name/path as the PhysX variant, so a
        # mounted-gripper override `over "root_joint" (active = false)` applies to both.
        def PhysicsFixedJoint "root_joint"
        {{
            rel physics:body1 = <{R}/base_link>
            point3f physics:localPos0 = (0, 0, 0)
            point3f physics:localPos1 = (0, 0, 0)
            quatf physics:localRot0 = {IDQ}
            quatf physics:localRot1 = {IDQ}
        }}

        over "Joints"
        {{
            over "left_finger_joint" (
                prepend apiSchemas = ["MjcJointAPI", "PhysicsDriveAPI:linear"]
            )
            {{
                float drive:linear:physics:damping = {DRIVE_DAMPING:g}
                float drive:linear:physics:maxForce = {tip_drive_force(TIPS[0][0]):g}
                float drive:linear:physics:stiffness = {DRIVE_STIFFNESS:g}
                float drive:linear:physics:targetPosition = 0
                uniform double mjc:armature = 0.001
                uniform double mjc:damping = 1
                uniform double[] mjc:solimplimit = {SOLIMP}
                uniform double[] mjc:solreflimit = [0.02, 2]
            }}

            # Rigid coupling: a MuJoCo joint equality (right = left) authored with a stiff
            # solref/solimp. NewtonMimicAPI would give the same constraint but with MuJoCo's
            # default softness (not authorable), which a loaded grasp overpowers: the right
            # finger gets pushed back by the object while the left one keeps closing.
            over "right_finger_joint" (
                prepend apiSchemas = ["MjcJointAPI", "MjcEqualityJointAPI"]
            )
            {{
                uniform double mjc:armature = 0.001
                uniform double mjc:coef0 = 0
                uniform double mjc:coef1 = 1
                uniform double mjc:damping = 1
                uniform double[] mjc:solimp = [0.99, 0.999, 0.0001, 0.5, 2]
                uniform double[] mjc:solimplimit = {SOLIMP}
                uniform double[] mjc:solref = [0.002, 1]
                uniform double[] mjc:solreflimit = [0.02, 2]
                rel mjc:target = <{R}/Joints/left_finger_joint>
            }}
        }}

        # MuJoCo pad-material tuning on top of the shared Newton GripMaterial.
        over "Physics"
        {{
            over "GripMaterial" (
                prepend apiSchemas = ["MjcMaterialAPI"]
            )
            {{
            }}
        }}
    }}
}}

# MuJoCo per-mesh solver tuning on top of the shared Newton convex-hull colliders:
# base_link: priority=1 + soft solref; fingers: group only; every fingertip type: the grip surface.
over "Meshes"
{{
{cols.rstrip()}
}}
''')



# ---------------------------------------------------------------- Stroke100 (100 mm stroke, P7L CAD)
# The "Stroke" variant set: Stroke50 (default, the original asset: nothing above changes for it) and Stroke100,
# the same gripper with 100 mm total opening. Stroke100 has its own base and finger bodies (baked by
# gen_hande_s100_parts.py); the fingertips are the stock ones, shifted TIP_SHIFT along Y (verified against the
# P7L fingertips to ~1 mm). Everything is authored in NEW layers that only compose under Stroke100, so the
# Stroke50 layers above stay byte-identical. The Stroke100 payloads sit in the strongest variant set
# (Stroke is listed first in variantSets), so they win over the Physics / Fingertip payloads.
STROKE100 = 0.050  # m, travel of each finger
TIP_SHIFT = STROKE100 - STROKE  # m, how much further out each finger (and its tip) is when open
MAX_OPENING_100 = 2 * STROKE100  # m, pad-to-pad at full open, Std tips, Outside mount
S100_LINKS = [("base_link", "base"), ("left_finger", "finger_left"), ("right_finger", "finger_right")]
S100_MESH = "mesh_s100"  # child of /Meshes/<link> holding the Stroke100 part (the stroke-50 mesh_0 is deactivated)


def s100_tip_opening(key):
    return round(TIP_OPENING[key] + 2 * TIP_SHIFT, 4)


def gen_s100():
    default = TIPS[0][0]
    swap = "".join(
        f'''    over "{link}"
    {{
        over "mesh_0" (
            active = false
        )
        {{
        }}

        def Xform "{S100_MESH}" (
            prepend references = @../parts/{N}_s100_{part}.usd@
        )
        {{
        }}
    }}

''' for link, part in S100_LINKS)
    shift = ""
    for side, sign in (("left", -1), ("right", 1)):
        shift += f'    over "fingertip_{side}"\n    {{\n'
        for key, _, _ in TIPS:
            shift += f'''        over "tip_{key}"
        {{
            double3 xformOp:translate = (0, {sign * TIP_SHIFT:g}, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}

'''
        shift = shift.rstrip("\n") + "\n    }\n\n"
    w(f"payloads/{N}_s100.usda", HDR + f'''(
    # "Stroke100" variant: the Hand-E with a 100 mm stroke (50 mm per finger). Its own base and finger bodies
    # (parts/{N}_s100_*.usd, baked from the P7L CAD by devel_helpers/gen_hande_s100_parts.py) replace the
    # stroke-50 ones, and the stock fingertips move {TIP_SHIFT * 1000:g} mm further out along Y. Each stroke-50 link mesh is deactivated and
    # the Stroke100 part added next to it as /Meshes/<link>/{S100_MESH}; its colliders are authored in the
    # Stroke100 physics layers.
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @./base.usda@
    ]
    upAxis = "Z"
)

over "Meshes"
{{
{swap.rstrip()}

    # Fingertips: every tip part is baked at the stroke-50 open position; here the fingers are {TIP_SHIFT * 1000:g} mm
    # further out. This is the tip itself, not the FingertipMount hook (the group's translate), so the Inside
    # offset still adds on top.
{shift.rstrip()}
}}

over "{N}"
{{
    over "{N}"
    {{
        over "base_link"
        {{
            over "grip_frame"
            {{
                float gripper_maxOpening = {MAX_OPENING_100:g}
            }}
        }}
    }}
}}
''')
    for key, var, desc in TIPS[1:]:
        w(f"payloads/{N}_s100_fingertip_{key}.usda", HDR + f'''(
    # "{var}" fingertip on the Stroke100 stroke: the grip frame\'s opening is the stroke-50 one plus
    # {2 * TIP_SHIFT * 1000:g} mm (each finger {TIP_SHIFT * 1000:g} mm further out). The tip\'s centre of mass as far out is in
    # {N}_s100_neutral_physics.usda; everything else about the tip comes from {N}_fingertip_{key}.usda.
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @./base.usda@
    ]
    upAxis = "Z"
)

over "{N}"
{{
    over "{N}"
    {{
        over "base_link"
        {{
            over "grip_frame"
            {{
                float gripper_maxOpening = {s100_tip_opening(key):g}
            }}
        }}
    }}
}}
''')


OPENING_OVER = f'''# base.usda, sublayered above, authors the stroke-50 opening: state the Stroke100 one over it.
over "{N}"
{{
    over "{N}"
    {{
        over "base_link"
        {{
            over "grip_frame"
            {{
                float gripper_maxOpening = {MAX_OPENING_100:g}
            }}
        }}
    }}
}}'''


def gen_s100_physics():
    link = lambda name, d, note="": f'''        {note}over "{name}"
        {{
{mp.mass_attrs(d, 12)}
        }}
'''
    joint = lambda name: f'''            over "{name}"
            {{
                float physics:upperLimit = {STROKE100:g}
            }}
'''
    note = "# left_finger turned 180 deg about Z.\n        "
    w(f"payloads/{N}_s100_neutral_physics.usda", HDR + f'''(
    # Engine-neutral physics deltas of the Stroke100 variant (UsdPhysics only): finger travel {STROKE100 * 1000:g} mm,
    # the Stroke100 base / finger mass properties (from its CAD assembly, the base brought to the weighed
    # {WEIGHED["s100"][0] * 1000:.2f} g with {TIP_NAME[WEIGHED["s100"][1]]} tips, like the stroke-50 ones), and each tip\'s
    # centre of mass {TIP_SHIFT * 1000:g} mm further out. Everything else is the stroke-50 value (drives, forces: the
    # datasheet is the same; tip masses: the same tips). Sublayered by the Stroke100
    # PhysX / Newton payloads, so it only composes under a Physics variant.
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    upAxis = "Z"
)

{TIP_SELECTION}
{{
    over "{N}"
    {{
{link("base_link", BASE_100)}
{link("left_finger", STUB_100)}
{link("right_finger", mp.turned_z180(STUB_100), note).rstrip()}

        over "Joints"
        {{
{joint("left_finger_joint")}
{joint("right_finger_joint").rstrip()}
        }}
    }}

{tip_mass_variants(TIP_SHIFT, com_only=True)}
}}
''')
    s100_cols = lambda block, engine: "\n".join(engine(f"{l}/{S100_MESH}", block) for l, _ in S100_LINKS)
    px = "".join(_collider(f"{l}/{S100_MESH}") + "\n" for l, _ in S100_LINKS)
    w(f"payloads/{N}_s100_physx_physics.usda", HDR + f'''(
    # PhysX colliders of the Stroke100 base and fingers (convex hulls of the baked meshes), on top of the Stroke100
    # neutral deltas. Everything else (articulation, drives, mimic, tip colliders) comes from
    # {N}_physx_physics.usda, which composes as well.
    # GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand.
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @./{N}_s100_neutral_physics.usda@,
        @./base.usda@
    ]
    upAxis = "Z"
)

over "Meshes"
{{
{px.rstrip()}
}}

{OPENING_OVER}
''')
    mjc_base = lambda i: f'''{i}    uniform int mjc:condim = 3
{i}    uniform double mjc:gap = 0
{i}    uniform int mjc:group = 2
{i}    uniform double mjc:margin = 0
{i}    uniform int mjc:priority = 1
{i}    uniform double[] mjc:solimp = {SOLIMP}
{i}    uniform double mjc:solmix = 1
{i}    uniform double[] mjc:solref = [0.004, 2]
'''
    mjc_finger = lambda i: f"{i}    uniform int mjc:group = 2\n"

    def newton_link(i, name, mjc):
        # ONE `over` per link: the Newton collider and the MuJoCo tuning of the stroke-50 link (base_link: priority 1 +
        # soft solref; fingers: group only)
        return f'''{i}over "{name}" (
{i}    prepend apiSchemas = {NEWTON_COLLIDER_APIS[:-1]}, "MjcCollisionAPI"]
{i})
{i}{{
{i}    uniform token physics:approximation = "convexHull"
{i}    bool physics:collisionEnabled = 1
{i}    float newton:contactGap = 0
{mjc(i)}{i}}}
'''
    nt = "\n".join(
        _newton_over(f"{l}/{S100_MESH}", lambda i, name, m=(mjc_base if l == "base_link" else mjc_finger): newton_link(i, name, m))
        for l, _ in S100_LINKS)
    w(f"payloads/{N}_s100_newton_physics.usda", HDR + f'''(
    defaultPrim = "{N}"
    doc = """Newton colliders of the Stroke100 base and fingers: convex hulls of the baked meshes (UsdPhysics + Newton*) plus
the MuJoCo collision tuning of the stroke-50 links (Mjc*), on top of the Stroke100 neutral deltas. Everything else
(articulation, drive, joint equality, tip colliders, pad material) comes from {N}_newton_physics.usda, which composes as well.
GENERATED by devel_helpers/gen_hande_layers.py -- do not edit by hand."""
    metersPerUnit = 1
    subLayers = [
        @./{N}_s100_neutral_physics.usda@,
        @./base.usda@
    ]
    upAxis = "Z"
)

over "Meshes"
{{
{nt.rstrip()}
}}

{OPENING_OVER}
''')

# ---------------------------------------------------------------- configuration + root
def gen_configuration():
    links = ["base_link", "left_finger", "right_finger", "left_fingertip", "right_fingertip"]
    site = '''            string isaac:nameOverride (
                displayName = "Name Override"
                doc = "Name override for prim lookup in base name search"
            )

            over "grip_frame" (
                prepend apiSchemas = ["IsaacSiteAPI"]
            )
            {
                string isaac:Description = "Tool center point (grasp frame) centered between the fingertips." (
                    displayName = "Reference Description"
                )
                uniform token isaac:forwardAxis = "Z" (
                    displayName = "Forward Axis"
                )
            }
'''
    lk = lambda n, extra="": f'''        over "{n}" (
            prepend apiSchemas = ["IsaacLinkAPI"]
        )
        {{
{extra}        }}

'''
    fj = lambda n: f'''            over "{n}" (
                prepend apiSchemas = ["IsaacJointAPI"]
            )
            {{
            }}
'''
    w(f"configuration/{N}_robot.usda", HDR + f'''(
    customLayerData = {{
        dictionary omni_layer = {{
            string authoring_layer = "../{N}.usda"
        }}
    }}
    defaultPrim = "World"
    endTimeCode = 0
    metersPerUnit = 1
    startTimeCode = -1
    upAxis = "Z"
)

over "{N}" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{{
    string[] isaac:changelog (
        displayName = "Changelog"
    )
    string isaac:description = "Robotiq Hand-E adaptive parallel-jaw gripper (2 sliding fingers, {2 * STROKE * 1000:g} mm stroke)." (
        displayName = "Description"
    )
    token isaac:license (
        displayName = "License"
    )
    string isaac:namespace (
        displayName = "Namespace"
        doc = "Namespace of the prim in Isaac Sim"
    )
    rel isaac:physics:robotJoints (
        displayName = "Robot Joints"
    )
    rel isaac:physics:robotLinks (
        displayName = "Robot Links"
    )
    prepend rel isaac:physics:robotLinks = [
''' + "".join(f"        <{R}/{l}>,\n" for l in links) + f'''    ]
    token isaac:robotType = "End Effector" (
        displayName = "Robot Type"
    )
    string isaac:source = "Robotiq" (
        displayName = "Source"
    )
    string isaac:version = "1.0.0" (
        displayName = "Version"
    )

    # robotJoints is variant-specific (authored per Physics variant); fingertip welds are
    # not listed, as on the 2F-85 / 2F-140. robotLinks stays shared: the bodies are the same
    # across variants.
    variantSet "Physics" = {{
        "PhysX" {{
            prepend rel isaac:physics:robotJoints = [
                <{R}/root_joint>,
                <{R}/Joints/left_finger_joint>,
                <{R}/Joints/right_finger_joint>,
            ]
        }}
        "Newton" {{
            prepend rel isaac:physics:robotJoints = [
                <{R}/root_joint>,
                <{R}/Joints/left_finger_joint>,
                <{R}/Joints/right_finger_joint>,
            ]
        }}
    }}

    over "{N}"
    {{
        string isaac:namespace (
            displayName = "Namespace"
            doc = "Namespace of the prim in Isaac Sim"
        )

''' + lk("base_link", site) + "".join(lk(l) for l in links[1:]) + f'''        over "Joints"
        {{
{fj("left_finger_joint")}
{fj("right_finger_joint")}        }}
    }}
}}
''')
    # Integration-path layer: just the PhysX variant stack + the base tree (no editor
    # Render prims / lights -- those do not belong in a gripper asset).
    w(f"configuration/{N}_config_physics_physx.usda", HDR + f'''(
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @../payloads/{N}_physx_physics.usda@,
        @../payloads/base.usda@
    ]
    upAxis = "Z"
)
''')


def gen_root(meta):
    s100_tips = "".join(
        f'''                "{var}" (
                    prepend payload = @./payloads/{N}_s100_fingertip_{key}.usda@
                ) {{

                }}
''' for key, var, _ in TIPS[1:])
    variants = "".join(
        f'''        "{var}" (
            prepend payload = @./payloads/{N}_fingertip_{key}.usda@
        ) {{

        }}
''' for key, var, _ in TIPS[1:])
    w(f"{N}.usda", HDR + f'''(
    customLayerData = {{
        # SR.001 requires these identity fields authored DIRECTLY in the root layer's
        # customLayerData (not only nested in SimReady_Metadata). They mirror the matching
        # SimReady_Metadata entries below.
        string asset_name = "{N}"
        string asset_type = "gripper"
        string source_file = "ROBOTIQ_HAND-E_NO_FINGERTIPS_20190924.step"
        string usd_date_generated = "2026-10-07"
        # SimReady provenance metadata (SimReady Foundations SR.003 / FET_033_STANDARD).
        # rigid_body_count / mass / asset_extents are COMPUTED from the default composed stage
        # by devel_helpers/gen_hande_layers.py -- re-run it instead of editing them by hand.
        dictionary SimReady_Metadata = {{
            string asset_name = "{N}"
            string asset_type = "gripper"
            string category = "robot_gripper"
            string author = "Robotiq"
            string asset_license = "CC-BY-4.0"
            string source_file = "ROBOTIQ_HAND-E_NO_FINGERTIPS_20190924.step"
            string usd_date_generated = "2026-10-07"
            string qcode = "{QCODE}"
            int rigid_body_count = {meta["bodies"]}
            float3 asset_extents = ({meta["ext"][0]:.4f}, {meta["ext"][1]:.4f}, {meta["ext"][2]:.4f})
            float mass = {meta["mass"]:.6f}
        }}
    }}
    defaultPrim = "{N}"
    metersPerUnit = 1
    subLayers = [
        @./configuration/{N}_robot.usda@
    ]
    upAxis = "Z"
)

def Xform "{N}" (
    kind = "component"
    prepend references = @./payloads/base.usda@
    variants = {{
        string Stroke = "Stroke50"
        string FingertipMount = "Outside"
        string Fingertip = "{TIPS[0][1]}"
        string Physics = "PhysX"
    }}
    # Stroke is listed first so its payloads (Stroke100) win over every other variant set's. FingertipMount
    # comes next: it must be stronger than Fingertip, whose payloads re-sublayer base.usda (translate = 0) and
    # would otherwise cancel the Inside offset.
    prepend variantSets = ["Stroke", "FingertipMount", "Fingertip", "Physics"]
)
{{
    string isaac:namespace (
        displayName = "Namespace"
        doc = "Namespace of the prim in Isaac Sim"
    )

    over "{N}"
    {{
        string isaac:namespace (
            displayName = "Namespace"
            doc = "Namespace of the prim in Isaac Sim"
        )
    }}

    variantSet "Physics" = {{
        "None" (
            customData = {{
                string[] variantPrimPaths = ["{N}/Joints"]
            }}
        ) {{
            over "{N}"
            {{
                over "Joints" (
                    active = false
                )
                {{
                }}
            }}

        }}
        "PhysX" (
            customData = {{
                string[] variantPrimPaths = ["."]
            }}
            prepend payload = @./payloads/{N}_physx_physics.usda@
        ) {{

        }}
        "Newton" (
            customData = {{
                string[] variantPrimPaths = ["."]
            }}
            prepend payload = @./payloads/{N}_newton_physics.usda@
        ) {{

        }}
    }}
    # Fingertip screw-hole row: "Outside" (default, the authored position) or "Inside" (every
    # fingertip moved {INSIDE_OFFSET * 1000:g} mm towards the gripper centerline).
    variantSet "FingertipMount" = {{
        "Outside" {{

        }}
        "Inside" (
            prepend payload = @./payloads/{N}_fingertip_mount_inside.usda@
        ) {{

        }}
    }}
    variantSet "Fingertip" = {{
        "{TIPS[0][1]}" {{

        }}
{variants}    }}
    # Total opening: "Stroke50" (default, the original Hand-E, 25 mm per finger) or "Stroke100" (100 mm, 50 mm per
    # finger, own base and fingers). Stroke100 carries its own Physics and Fingertip deltas, as nested variant sets
    # selected by the same names.
    variantSet "Stroke" = {{
        "Stroke50" {{

        }}
        "Stroke100" (
            prepend payload = @./payloads/{N}_s100.usda@
            prepend variantSets = ["Fingertip", "Physics"]
        ) {{
            variantSet "Physics" = {{
                "None" {{

                }}
                "PhysX" (
                    prepend payload = @./payloads/{N}_s100_physx_physics.usda@
                ) {{

                }}
                "Newton" (
                    prepend payload = @./payloads/{N}_s100_newton_physics.usda@
                ) {{

                }}
            }}
            variantSet "Fingertip" = {{
                "{TIPS[0][1]}" {{

                }}
{s100_tips}            }}
        }}
    }}
}}
''')


def compute_metadata():
    st = Usd.Stage.Open(os.path.join(ROOT, f"{N}.usda"))
    bodies, mass = 0, 0.0
    for p in st.Traverse():
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies += 1
            mass += p.GetAttribute("physics:mass").Get() or 0.0
    r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default"]).ComputeWorldBound(st.GetDefaultPrim()).ComputeAlignedRange()
    return dict(bodies=bodies, mass=mass, ext=tuple(r.GetSize()))


if __name__ == "__main__":
    gen_base()
    gen_tip_payloads()
    gen_body_mass()
    gen_fingertip_physics()
    gen_kinematics()
    gen_physx_common()
    gen_physx()
    gen_newton_common()
    gen_newton()
    gen_s100()
    gen_s100_physics()
    gen_configuration()
    gen_root(dict(bodies=0, mass=0.0, ext=(0, 0, 0)))  # first pass so the stage composes
    meta = compute_metadata()
    gen_root(meta)
    print("SimReady metadata:", meta)
