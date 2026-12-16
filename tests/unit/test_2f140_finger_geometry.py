"""The 2F-140's finger parts sit on its joints, the right finger is the left one turned, and every fingertip variant
seats on its finger's mount (GitHub #188).

The parts are baked in the gripper frame at the open pose, so these checks read the meshes alone.
"""

from pathlib import Path

import numpy as np
import pytest
import trimesh
from pxr import Usd, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parents[2] / "grippers" / "Robotiq_2F_140"
PART = str(ROOT / "parts" / "Robotiq_2F_140_{}.usd")
TURN = trimesh.transformations.rotation_matrix(np.pi, (0, 0, 1))  # the right part is the left one turned about Z
TIPS = ("flat", "silicone", "vgroove", "tsf140")
SYMMETRY_TOL = 1e-6  # m, per vertex
BORE_TOL = 5e-5  # m, a pivot bore's centre from its joint axis (the mesh's facets are coarser than that)
SEAT_TOL = 2e-5  # m, a tip's seat face from its finger's mount face, a tip's mount hole from the finger's
FIT_TOL = 1e-4  # m, the spread (largest minus smallest) of a fitted circle's points' distances from its centre
FACING = 0.999999  # cosine: a face's normal is along Z (0.08 deg)
# m, (x, |y|): the finger's two dowel holes and its screw hole on its mount face, and the tip's on its seat face
MOUNT_HOLES = ((-0.0045, 0.0838), (0.0, 0.0838), (0.0045, 0.0838))
HOLE_NEAR = 1e-3  # m, a hole's centre from its MOUNT_HOLES entry
# (part, joint, radius (m), section planes' x (m)): the round features centred on a joint's axis. The inner knuckle's
# distal end is a 180 deg round about its pin, not a bore. The outer knuckle's mesh has no bore at either joint.
BORES = (
    ("inner_finger", "inner_finger_joint", 0.0025, (-0.012, 0.012)),
    ("inner_finger", "inner_finger_knuckle_joint", 0.0025, (-0.012, 0.012)),
    ("inner_knuckle", "inner_knuckle_joint", 0.003, (-0.016, 0.016)),
    ("inner_knuckle", "inner_finger_knuckle_joint", 0.0059, (-0.012, 0.012)),
    ("outer_finger", "outer_finger_joint", 0.003, (-0.012, 0.012)),
)
RADIUS_TOL = 1.5e-4  # m, a fitted circle's radius from the feature's
PENETRATION_TOL = 5e-5  # m, how deep a tip and its finger may overlap (the meshes' facets)


def _mesh(name: str) -> trimesh.Trimesh:
    """Every mesh of the part, in the gripper frame, as one triangle mesh."""
    stage = Usd.Stage.Open(PART.format(name))
    cache = UsdGeom.XformCache()
    meshes = []
    for prim in stage.Traverse():
        if prim.IsA(UsdGeom.Mesh):
            mesh = UsdGeom.Mesh(prim)
            assert (np.asarray(mesh.GetFaceVertexCountsAttr().Get()) == 3).all(), f"{name} {prim.GetPath()}: not a triangle mesh"
            faces = np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
            part = trimesh.Trimesh(np.array(mesh.GetPointsAttr().Get(), dtype=float), faces, process=False)
            meshes.append(part.apply_transform(np.array(cache.GetLocalToWorldTransform(prim)).T))  # USD: row vectors
    assert meshes, f"{name}: no mesh"
    return trimesh.util.concatenate(meshes)


def _circles(loops) -> list[tuple[np.ndarray, float]]:
    """(centre, radius) of each 2D point loop that is a circle."""
    fits = (trimesh.nsphere.fit_nsphere(loop) for loop in loops if len(loop) >= 8)
    return [(c, r) for c, r, spread in fits if spread < FIT_TOL]


def _flat_face(mesh: trimesh.Trimesh, nz: float) -> tuple[np.ndarray, list[np.ndarray]]:
    """The largest flat face whose normal is (0, 0, nz): its vertices and its boundary loops."""
    mesh = mesh.copy()
    mesh.merge_vertices()
    face = mesh.facets[np.argmax(np.where(mesh.facets_normal[:, 2] * nz > FACING, mesh.facets_area, 0.0))]
    return mesh.vertices[np.unique(mesh.faces[face])], [np.asarray(d) for d in mesh.outline(face).discrete]


def _joints() -> dict[str, np.ndarray]:
    stage = Usd.Stage.Open(str(ROOT / "payloads" / "Robotiq_2F_140_kinematics_physics.usda"))
    return {
        p.GetName(): np.array(UsdPhysics.Joint(p).GetLocalPos0Attr().Get(), dtype=float)
        for p in stage.Traverse()
        if p.IsA(UsdPhysics.RevoluteJoint)
    }


@pytest.mark.parametrize(
    ("part", "base"),
    [
        ("outer_knuckle", "turned"),
        ("outer_finger", "turned"),
        ("inner_knuckle", "turned over"),
        ("inner_finger", "turned"),
        *[(f"fingertip_{t}", "turned") for t in TIPS],
    ],
)
def test_right_part_matches_left(part: str, base: str) -> None:
    left, right = _mesh(f"{part}_left").vertices, _mesh(f"{part}_right").vertices
    expected = trimesh.transform_points(left, TURN)
    if base == "turned over":  # then turned 180 deg about its own pivot line (the right inner knuckle joints)
        j = _joints()
        p1, p2 = j["right_inner_knuckle_joint"], j["right_inner_finger_knuckle_joint"]
        expected = trimesh.transform_points(expected, trimesh.transformations.rotation_matrix(np.pi, p2 - p1, p1))
    err = np.abs(right - expected).max()
    assert err < SYMMETRY_TOL, f"{part}: the right part is {err * 1e3:.3f} mm off the left one {base}"


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize(("part", "joint", "radius", "planes"), BORES)
def test_bores_on_joints(side: str, part: str, joint: str, radius: float, planes: tuple[float, float]) -> None:
    """The part's round feature about a joint, sectioned near both of its ends, is centred on the joint."""
    name = f"{side}_{joint}"
    axis = _joints()[name][1:]
    mesh = _mesh(f"{part}_{side}")
    for x in planes:
        loops = [np.asarray(d)[:, 1:] for d in mesh.section(plane_origin=(x, 0, 0), plane_normal=(1, 0, 0)).discrete]
        # each loop's points on the feature: within RADIUS_TOL of its radius about the joint
        arcs = [p[np.abs(np.linalg.norm(p - axis, axis=1) - radius) < RADIUS_TOL] for p in loops]
        circles = [c for c, r in _circles(arcs) if abs(r - radius) < RADIUS_TOL]
        assert circles, f"{side} {part}: no r = {radius * 1e3} mm circle around {name} at x = {x}"
        off = min(np.linalg.norm(c - axis) for c in circles)
        assert off < BORE_TOL, f"{side} {part}: the r = {radius * 1e3} mm circle is {off * 1e3:.3f} mm off {name} (x = {x})"


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("tip", TIPS)
def test_tip_seats_on_finger(side: str, tip: str) -> None:
    """The tip's seat face lies on the finger's mount face, centred on it and flush with its back edge, and the variant
    tips' mount holes line up with the finger's (the flat tip's holes do not reach its seat face)."""
    s = -1.0 if side == "left" else 1.0
    fmesh, tmesh = _mesh(f"inner_finger_{side}"), _mesh(f"fingertip_{tip}_{side}")
    (fv, mount), (tv, seat) = _flat_face(fmesh, 1.0), _flat_face(tmesh, -1.0)  # the finger's top, the tip's bottom
    gap = tv[0, 2] - fv[0, 2]
    assert abs(gap) < SEAT_TOL, f"{side} {tip}: the seat face is {gap * 1e3:+.3f} mm from the finger's mount face"
    dx = (tv[:, 0].min() + tv[:, 0].max() - fv[:, 0].min() - fv[:, 0].max()) / 2
    assert abs(dx) < SEAT_TOL, f"{side} {tip}: the seat face is centred {dx * 1e3:+.3f} mm off the mount face in x"
    dy = np.abs(tv[:, 1]).max() - np.abs(fv[:, 1]).max()
    assert abs(dy) < SEAT_TOL, f"{side} {tip}: the seat face's back edge is {dy * 1e3:+.3f} mm off the mount face's"
    if tip == "flat":
        return
    holes = [[c for c, _ in _circles(loop[:, :2] for loop in face)] for face in (mount, seat)]
    for x, y in MOUNT_HOLES:
        c0 = np.array([x, s * y])
        fh, th = (min(h, key=lambda c: np.linalg.norm(c - c0), default=c0 + 1.0) for h in holes)
        assert max(np.linalg.norm(fh - c0), np.linalg.norm(th - c0)) < HOLE_NEAR, (
            f"{side} {tip}: mount hole near {c0 * 1e3} mm not found"
        )
        off = np.linalg.norm(fh - th)
        assert off < SEAT_TOL, f"{side} {tip}: mount hole near {c0 * 1e3} mm off the finger's by {off * 1e3:.3f} mm"


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("tip", TIPS)
def test_tip_does_not_cut_into_finger(side: str, tip: str) -> None:
    """No tip vertex lies deeper than PENETRATION_TOL inside its finger, nor a finger vertex inside the tip. The flat
    tip's mesh has no holes for the finger's dowel pins and screw head, so only the first holds for it."""
    fmesh, tmesh = _mesh(f"inner_finger_{side}"), _mesh(f"fingertip_{tip}_{side}")
    depth = trimesh.proximity.signed_distance(fmesh, tmesh.vertices).max()  # > 0 inside
    assert depth < PENETRATION_TOL, f"{side} {tip}: the tip cuts {depth * 1e3:.3f} mm into the finger"
    if tip != "flat":
        depth = trimesh.proximity.signed_distance(tmesh, fmesh.vertices).max()
        assert depth < PENETRATION_TOL, f"{side} {tip}: the finger cuts {depth * 1e3:.3f} mm into the tip"
