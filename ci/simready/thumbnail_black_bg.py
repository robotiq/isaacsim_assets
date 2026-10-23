#!/usr/bin/env python3
"""Build (or check) each gripper's standard SimReady thumbnail on a black background.

SimReady Central's REVIEW.004 wants `.thumbs/256x256/<root>.usda.png` to show the
asset on a black background. It is built from the render `<root>.usda_transparent.png`
(straight alpha from the renderer) composited over pure #000000, so the lighting,
framing and antialiased edges stay exactly as rendered.

    python3 ci/simready/thumbnail_black_bg.py            # regenerate all grippers
    python3 ci/simready/thumbnail_black_bg.py --check    # fail if one is not black or not up to date
    python3 ci/simready/thumbnail_black_bg.py --check grippers/Robotiq_2F_85
"""

import argparse
import sys
from pathlib import Path

from PIL import Image, ImageChops

REPO = Path(__file__).resolve().parents[2]
SIZE = 256
BLACK = (0, 0, 0)


def thumb_paths(gripper_dir: Path) -> tuple[Path, Path]:
    name = gripper_dir.name
    thumbs = gripper_dir / ".thumbs" / f"{SIZE}x{SIZE}"
    return thumbs / f"{name}.usda.png", thumbs / f"{name}.usda_transparent.png"


def composite(transparent: Path) -> Image.Image:
    rgba = Image.open(transparent).convert("RGBA")
    background = Image.new("RGBA", rgba.size, BLACK + (255,))
    return Image.alpha_composite(background, rgba).convert("RGB")


def check(standard: Path, transparent: Path) -> list[str]:
    for path in (standard, transparent):
        if not path.is_file():
            return [f"{path.name} is missing"]
    image = Image.open(standard)
    if image.mode != "RGB":
        # A transparent image would pass the colour checks below: its clear pixels are stored as (0,0,0,0).
        return [f"mode is {image.mode}, expected RGB (no alpha)"]
    errors = []
    if image.size != (SIZE, SIZE):
        errors.append(f"{image.width}x{image.height}, expected {SIZE}x{SIZE}")
    w, h = image.size
    most_common = max(image.getcolors(w * h))[1]
    if most_common != BLACK:
        errors.append(f"background is #{'%02x%02x%02x' % most_common}, not #000000")
    corners = [image.getpixel(p) for p in ((0, 0), (w - 1, 0), (0, h - 1), (w - 1, h - 1))]
    if any(c != BLACK for c in corners):
        errors.append(f"corner pixels are not black: {corners}")
    expected = composite(transparent)
    if expected.size != image.size or ImageChops.difference(expected, image).getbbox() is not None:
        errors.append(f"differs from {transparent.name} over black: run this script to rebuild it")
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("grippers", nargs="*", type=Path,
                        help="gripper folders (default: every grippers/Robotiq_* folder)")
    parser.add_argument("--check", action="store_true",
                        help="only verify the standard thumbnails; write nothing")
    args = parser.parse_args()

    grippers = args.grippers or sorted(p for p in (REPO / "grippers").glob("Robotiq_*") if p.is_dir())
    failed = False
    for gripper in grippers:
        standard, transparent = thumb_paths(gripper)
        if not args.check and transparent.is_file():
            composite(transparent).save(standard, optimize=True)
        errors = check(standard, transparent)
        failed |= bool(errors)
        status = "FAIL: " + "; ".join(errors) if errors else "ok (black background)"
        print(f"{standard.resolve().relative_to(REPO)}: {status}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
