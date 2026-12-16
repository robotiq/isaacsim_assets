import pytest

from tactile.readers import MM_PER_M, split_hits, taxel_depth_mm

STANDOFF = 0.02
HALF = 0.002
FINGER_BACK_MM = 10.0
BEYOND_PAD_MM = -8.0
ROOT = "/World/Gripper/Robotiq_2F_85"
BOX = "/World/Box"


def at(mm_behind_face: float) -> float:
    """Ray distance of a surface this far behind the pad face (negative: in front of it)."""
    return STANDOFF + HALF - mm_behind_face / MM_PER_M


def depth(objects, finger=(at(FINGER_BACK_MM),)):
    return taxel_depth_mm(list(objects), list(finger), STANDOFF, HALF)


def test_no_hits_reads_zero():
    assert depth([]) == 0.0


def test_object_on_the_pad_face_reads_zero():
    assert depth([at(0.0)]) == pytest.approx(0.0)


def test_object_clear_of_the_pad_reads_zero():
    assert depth([at(BEYOND_PAD_MM)]) == 0.0


def test_object_sunk_into_the_pad_reads_its_depth():
    assert depth([at(1.0)]) == pytest.approx(1.0)


def test_firm_grip_deeper_than_the_soft_layer_reads_its_depth():
    assert depth([at(3.5)]) == pytest.approx(3.5)


def test_object_holding_the_ray_start_reads_zero():
    assert depth([0.0]) == 0.0


def test_thin_object_between_the_ray_start_and_the_finger_reads_zero():
    assert depth([at(FINGER_BACK_MM + 5.0)]) == 0.0


def test_object_on_the_finger_back_surface_reads_zero():
    assert depth([at(FINGER_BACK_MM)]) == 0.0


def test_object_behind_the_finger_does_not_hide_a_contact_on_the_pad():
    assert depth([0.0, at(FINGER_BACK_MM + 5.0), at(1.0)]) == pytest.approx(1.0)


def test_the_first_surface_past_the_finger_sets_the_depth():
    assert depth([at(0.5), at(2.0)]) == pytest.approx(2.0)


def test_the_first_finger_surface_is_the_boundary():
    finger = (at(FINGER_BACK_MM), at(FINGER_BACK_MM - 2.0))
    assert depth([at(FINGER_BACK_MM + 5.0)], finger) == 0.0


def test_a_firm_grip_past_a_front_finger_piece_reads_its_depth():
    finger = (at(FINGER_BACK_MM), at(2.0))
    assert depth([at(3.5)], finger) == pytest.approx(3.5)


def test_ray_starting_inside_the_finger_keeps_every_object_hit():
    assert depth([at(1.0)], finger=()) == pytest.approx(1.0)


@pytest.mark.parametrize("side, other", [("left", "right"), ("right", "left")])
def test_only_the_rays_own_fingertip_is_its_finger(side, other):
    hits = [(0.01, f"{ROOT}/{side}_fingertip/visuals/case"), (0.02, f"{ROOT}/{other}_fingertip/visuals/case"),
            (0.005, f"{ROOT}/{side}_inner_finger/visuals/finger"), (0.03, BOX)]
    assert split_hits(hits, ROOT, side) == ([0.03], [0.01])


def test_a_collider_on_the_fingertip_link_itself_is_the_finger():
    assert split_hits([(0.01, f"{ROOT}/left_fingertip")], ROOT, "left") == ([], [0.01])


def test_a_link_sharing_the_fingertip_name_prefix_is_not_the_finger():
    assert split_hits([(0.01, f"{ROOT}/left_fingertip_2/case")], ROOT, "left") == ([], [])


def test_hits_without_a_collider_are_ignored():
    assert split_hits([(0.01, ""), (0.02, None)], ROOT, "left") == ([], [])
