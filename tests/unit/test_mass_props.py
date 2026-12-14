"""devel_helpers/mass_props.py: the glue the layer generators put around trimesh's and scipy's math."""

import math

import numpy as np
import pytest
import trimesh
from scipy.spatial.transform import Rotation

import mass_props as mp

SIZE = np.array([0.01, 0.02, 0.03])  # m, a box with three different sides
CENTRE = np.array([0.1, -0.05, 0.2])  # m, away from the origin, as a gripper part is
MASS = 0.05  # kg


def _box(size=SIZE, centre=CENTRE):
    m = trimesh.creation.box(extents=size)
    return np.asarray(m.vertices) + centre, np.asarray(m.faces)


def _box_inertia(mass, size):
    a, b, c = size
    return mass / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])


def _random_rotation(seed):
    return Rotation.random(random_state=seed).as_matrix()


def test_signed_volume_counts_outward_faces_positive():
    pts, faces = _box()
    assert mp.signed_volume(pts, faces) == pytest.approx(np.prod(SIZE), rel=1e-12)
    assert mp.signed_volume(pts, faces[:, ::-1]) == pytest.approx(-np.prod(SIZE), rel=1e-12)


def test_scaled_box_matches_the_closed_form():
    pts, faces = _box()
    d = mp.scaled(pts, faces, MASS)
    assert d["mass"] == MASS
    assert d["volume"] == pytest.approx(np.prod(SIZE), rel=1e-12)
    np.testing.assert_allclose(d["com"], CENTRE, atol=1e-12)
    np.testing.assert_allclose(mp.tensor(d), _box_inertia(MASS, SIZE), atol=1e-15)


def test_scaled_rotated_box_keeps_its_tensor():
    r = _random_rotation(1)
    pts, faces = _box(centre=np.zeros(3))
    d = mp.scaled(pts @ r.T + CENTRE, faces, MASS)
    np.testing.assert_allclose(mp.tensor(d), r @ _box_inertia(MASS, SIZE) @ r.T, atol=1e-15)


def test_mesh_props_refuses_an_open_mesh():
    pts, faces = _box()
    with pytest.raises(ValueError, match="not closed"):
        mp.mesh_props(pts, faces[1:])


def test_mesh_props_refuses_inward_faces():
    pts, faces = _box()
    with pytest.raises(ValueError, match="no volume"):
        mp.mesh_props(pts, faces[:, ::-1])


def test_principal_gives_sorted_moments_and_right_handed_axes():
    r = _random_rotation(2)
    diag = np.array([1e-6, 2e-6, 3e-6])
    d = mp.principal(MASS, CENTRE, r @ np.diag(diag) @ r.T)
    np.testing.assert_allclose(d["diag"], diag, rtol=1e-9)
    assert np.linalg.det(mp.rot_of(d["axes"])) == pytest.approx(1.0)
    np.testing.assert_allclose(mp.tensor(d), r @ np.diag(diag) @ r.T, atol=1e-18)


def test_combine_two_halves_is_the_whole_box():
    half = SIZE * [0.5, 1, 1]
    shift = np.array([SIZE[0] / 4, 0, 0])
    halves = [mp.scaled(*_box(half, CENTRE + s), MASS / 2) for s in (-shift, shift)]
    whole = mp.combine(halves)
    assert whole["mass"] == pytest.approx(MASS)
    np.testing.assert_allclose(whole["com"], CENTRE, atol=1e-12)
    np.testing.assert_allclose(mp.tensor(whole), _box_inertia(MASS, SIZE), atol=1e-15)


def test_quat_of_has_a_non_negative_w_and_round_trips():
    for seed in range(20):
        r = _random_rotation(seed)
        q = mp.quat_of(r)
        assert q[0] >= 0
        assert math.isclose(np.linalg.norm(q), 1.0)
        np.testing.assert_allclose(mp.rot_of(q), r, atol=1e-12)


@pytest.mark.parametrize("centre", [(0.0, 0.0, 0.0), (0.03, -0.01, 0.5)])
def test_turned_z180_turns_the_body_about_the_vertical_through_centre(centre):
    r = _random_rotation(3)
    d = dict(mass=MASS, com=tuple(CENTRE), diag=(1e-6, 2e-6, 3e-6), axes=mp.quat_of(r))
    t = mp.turned_z180(d, centre)
    rz = np.diag([-1.0, -1.0, 1.0])
    c = np.array(centre)
    np.testing.assert_allclose(t["com"], c + rz @ (CENTRE - c), atol=1e-15)
    np.testing.assert_allclose(mp.tensor(t), rz @ mp.tensor(d) @ rz.T, atol=1e-18)
    assert (t["mass"], t["diag"]) == (d["mass"], d["diag"])


def test_turned_z180_keeps_the_digits_of_its_input():
    d = dict(mass=MASS, com=(0.1, 0.2, 0.3), diag=(1e-6, 2e-6, 3e-6), axes=(0.506663, 0.492847, -0.511722, -0.488401))
    assert sorted(map(abs, mp.turned_z180(d)["axes"])) == sorted(map(abs, d["axes"]))


def test_mass_attrs_writes_the_four_usd_attributes():
    d = dict(mass=0.0123456789012, com=(1, 2, 3), diag=(4, 5, 6), axes=(1, 0, 0, 0))
    assert mp.mass_attrs(d, 4).splitlines() == [
        "    point3f physics:centerOfMass = (1, 2, 3)",
        "    float3 physics:diagonalInertia = (4, 5, 6)",
        "    float physics:mass = 0.0123456789",
        "    quatf physics:principalAxes = (1, 0, 0, 0)",
    ]


def _write_part(path, counts, indices, points):
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.CreateNew(str(path))
    m = UsdGeom.Mesh.Define(stage, "/World/mesh_0")
    m.GetPointsAttr().Set(points)
    m.GetFaceVertexCountsAttr().Set(counts)
    m.GetFaceVertexIndicesAttr().Set(indices)
    stage.Save()


def test_part_mesh_reads_a_triangle_mesh(tmp_path):
    pytest.importorskip("pxr")
    pts, faces = _box()
    _write_part(tmp_path / "box.usda", [3] * len(faces), faces.ravel().tolist(), pts.tolist())
    p, f = mp.part_mesh(str(tmp_path / "box.usda"))
    np.testing.assert_allclose(p, pts, atol=1e-12)
    np.testing.assert_array_equal(f, faces)
    assert mp.body(str(tmp_path / "box.usda"), MASS)["volume"] == pytest.approx(np.prod(SIZE))


def test_part_mesh_refuses_quads(tmp_path):
    pytest.importorskip("pxr")
    # three quads: their 12 indices would reshape into 4 triangles without an error
    pts = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)]
    _write_part(tmp_path / "quads.usda", [4, 4, 4], [0, 1, 2, 3] * 3, pts)
    with pytest.raises(ValueError, match="not a triangle mesh"):
        mp.part_mesh(str(tmp_path / "quads.usda"))
