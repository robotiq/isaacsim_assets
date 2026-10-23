"""ci/simready/thumbnail_black_bg.py: the REVIEW.004 thumbnail check, on small synthetic images."""

import importlib.util
from pathlib import Path

import pytest
from PIL import Image

_SPEC = importlib.util.spec_from_file_location(
    "thumbnail_black_bg", Path(__file__).resolve().parents[2] / "ci/simready/thumbnail_black_bg.py")
tb = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(tb)


@pytest.fixture
def gripper(tmp_path):
    """A gripper folder whose transparent render is a white square on clear pixels."""
    folder = tmp_path / "Robotiq_Test"
    _, transparent = tb.thumb_paths(folder)
    transparent.parent.mkdir(parents=True)
    render = Image.new("RGBA", (tb.SIZE, tb.SIZE), (0, 0, 0, 0))
    render.paste((255, 255, 255, 255), (96, 96, 160, 160))
    render.save(transparent)
    return folder


def check(folder):
    return tb.check(*tb.thumb_paths(folder))


def test_built_thumbnail_passes(gripper):
    standard, transparent = tb.thumb_paths(gripper)
    tb.composite(transparent).save(standard)
    assert check(gripper) == []


def test_dark_grey_background_fails(gripper):
    standard, transparent = tb.thumb_paths(gripper)
    grey = Image.new("RGBA", (tb.SIZE, tb.SIZE), (26, 26, 26, 255))
    Image.alpha_composite(grey, Image.open(transparent)).convert("RGB").save(standard)
    errors = check(gripper)
    assert any("#1a1a1a" in e for e in errors)


def test_transparent_image_fails(gripper):
    standard, transparent = tb.thumb_paths(gripper)
    Image.open(transparent).save(standard)
    assert check(gripper) == ["mode is RGBA, expected RGB (no alpha)"]


def test_larger_image_fails(gripper):
    standard, _ = tb.thumb_paths(gripper)
    Image.new("RGB", (2 * tb.SIZE, 2 * tb.SIZE), tb.BLACK).save(standard)
    assert any(f"expected {tb.SIZE}x{tb.SIZE}" in e for e in check(gripper))


def test_stale_thumbnail_fails(gripper):
    """A black thumbnail that no longer matches its transparent render (re-rendered, not rebuilt)."""
    standard, _ = tb.thumb_paths(gripper)
    Image.new("RGB", (tb.SIZE, tb.SIZE), tb.BLACK).save(standard)
    errors = check(gripper)
    assert len(errors) == 1 and "differs from" in errors[0]
