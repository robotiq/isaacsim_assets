"""devel_helpers/gen_hande_layers.py: the Hand-E base takes the weighed gripper's mass less its fingers and tips."""

import pytest

import gen_hande_layers as g
import mass_props as mp


@pytest.mark.parametrize(("cad", "stub", "stroke", "base_mass"), [
    (g.BASE_CAD, g.STUB, "s50", 0.785656),
    (g.BASE_100_CAD, g.STUB_100, "s100", 0.869144),
])
def test_weighed_base(cad, stub, stroke, base_mass):
    base = g.weighed_base(cad, stub, stroke)
    total, tip = g.WEIGHED[stroke]
    assert base["mass"] == pytest.approx(base_mass, abs=1e-6)
    assert base["mass"] + 2 * (stub["mass"] + g.TIP_MASS[tip]) == pytest.approx(total, abs=1e-6)
    assert base["com"] == cad["com"] and base["axes"] == cad["axes"]
    assert base["diag"] == pytest.approx([d * base_mass / cad["mass"] for d in cad["diag"]], rel=1e-5)


def test_rescaled_keeps_the_frame():
    d = dict(mass=2.0, com=(0.1, 0.2, 0.3), diag=(1e-3, 2e-3, 3e-3), axes=(1.0, 0.0, 0.0, 0.0))
    r = mp.rescaled(d, 1.0)
    assert r == dict(d, mass=1.0, diag=(5e-4, 1e-3, 1.5e-3))
