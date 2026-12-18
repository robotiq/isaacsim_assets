"""Rigid-body mass properties for the layer generators: from a baked part's closed mesh, or from given values.

A body is a dict(mass, com, diag, axes): mass (kg), centre of mass (m), principal moments of inertia about it (kg m^2)
and the principal axes as a (w, x, y, z) quaternion. The mesh integrals are trimesh's and the rotations scipy's
(scipy>=1.14, for `scalar_first`).
"""
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

# A closed surface encloses the same volume wherever the origin is; a mesh whose volume moves by more than this fraction
# when the origin moves by the mesh's own size has a hole or a flipped face.
CLOSURE_TOL = 1e-4


def part_mesh(path):
    """Points (m) and triangle indices of a baked part's /World/mesh_0."""
    from pxr import Usd, UsdGeom  # only reading a part needs the USD bindings

    st = Usd.Stage.Open(path)  # held: the prim is invalid once its stage is released
    m = UsdGeom.Mesh(st.GetPrimAtPath("/World/mesh_0"))
    if any(n != 3 for n in m.GetFaceVertexCountsAttr().Get()):
        raise ValueError(f"{path}: not a triangle mesh")
    pts = np.array(m.GetPointsAttr().Get(), dtype=float)
    idx = np.array(m.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    return pts, idx


def signed_volume(points, faces):
    """The volume a triangle mesh encloses, from the tetrahedra between each face and the origin (outward faces count +)."""
    a, b, c = (points[faces[:, i]] for i in range(3))
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6.0)


def mesh_props(points, faces):
    """Volume (m^3), centre of mass (m) and the inertia tensor about it per unit density (m^5) of a closed triangle mesh."""
    props = trimesh.Trimesh(points, faces, process=False).mass_properties
    vol, com = float(props.volume), np.asarray(props.center_mass)
    if not vol > 0:
        raise ValueError(f"the mesh encloses no volume ({vol:g} m^3): inward faces?")
    moved = signed_volume(points + np.ptp(points, axis=0), faces)
    if abs(moved - signed_volume(points, faces)) > CLOSURE_TOL * vol:
        raise ValueError("the mesh is not closed: its volume depends on the origin")
    if (com < points.min(axis=0)).any() or (com > points.max(axis=0)).any():
        raise ValueError(f"the centre of mass {com} lies outside the mesh's bounding box")
    return vol, com, np.asarray(props.inertia)


def principal(mass, com, inertia):
    """The body of an inertia tensor (kg m^2, about the CoM): its principal moments and a right-handed set of axes."""
    w, vecs = np.linalg.eigh(inertia)
    if np.linalg.det(vecs) < 0:
        vecs[:, 2] *= -1
    return dict(mass=mass, com=tuple(com), diag=tuple(w), axes=quat_of(vecs))


def scaled(points, faces, mass):
    """A mesh's body at uniform density, scaled to `mass` (kg), with its volume."""
    vol, com, inertia = mesh_props(points, faces)
    return dict(principal(mass, com, inertia * mass / vol), volume=vol)


def body(path, mass):
    """A baked part's body: its mesh at uniform density, scaled to `mass` (kg)."""
    return scaled(*part_mesh(path), mass)


def rescaled(d, mass):
    """The body `d` at `mass` (kg): same centre of mass and axes, its moments scaled by the same ratio."""
    return dict(d, mass=mass, diag=tuple(float(f"{v * mass / d['mass']:.6g}") for v in d["diag"]))


def tensor(d):
    """The inertia tensor (kg m^2, about the CoM, gripper frame) of the body `d`."""
    r = rot_of(d["axes"])
    return r @ np.diag(d["diag"]) @ r.T


def combine(bodies):
    """One rigid body made of `bodies`: their total mass, common CoM and inertia (parallel-axis theorem)."""
    m = sum(d["mass"] for d in bodies)
    com = sum(d["mass"] * np.array(d["com"]) for d in bodies) / m
    inertia = np.zeros((3, 3))
    for d in bodies:
        off = np.array(d["com"]) - com
        inertia += tensor(d) + d["mass"] * (off @ off * np.eye(3) - np.outer(off, off))
    return principal(m, com, inertia)


def quat_of(r):
    """(w, x, y, z) of a rotation matrix, with w >= 0."""
    q = Rotation.from_matrix(r).as_quat(scalar_first=True)
    return tuple(float(v) for v in (-q if q[0] < 0 else q))


def rot_of(q):
    """Rotation matrix of a (w, x, y, z) quaternion."""
    return Rotation.from_quat(q, scalar_first=True).as_matrix()


def turned_z180(d, centre=(0.0, 0.0, 0.0)):
    """The body `d` turned 180 degrees about the vertical axis through `centre` (gripper frame): mass and moments kept.

    The axes are the product (0, 0, 0, 1) * q, exact in the input's digits: a permutation and two signs."""
    c = np.array(centre, dtype=float)
    p = np.array(d["com"], dtype=float) - c
    w, x, y, z = d["axes"]
    return dict(d, com=tuple(float(v) for v in c + (-p[0], -p[1], p[2])), axes=(-z, -y, x, w))


def fmt3(t):
    return "(%.9g, %.9g, %.9g)" % tuple(t)


def fmt_quat(q):
    return "(%.9g, %.9g, %.9g, %.9g)" % tuple(q)


def mass_attrs(d, pad):
    """The UsdPhysics mass attributes of the body `d`, one per line, indented by `pad` spaces."""
    return "\n".join(" " * pad + a for a in (f'point3f physics:centerOfMass = {fmt3(d["com"])}',
                                             f'float3 physics:diagonalInertia = {fmt3(d["diag"])}',
                                             f'float physics:mass = {d["mass"]:.9g}',
                                             f'quatf physics:principalAxes = {fmt_quat(d["axes"])}'))
