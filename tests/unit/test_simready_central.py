"""ci/simready/central.py: the SimReady Central queries submit.sh relies on (no network)."""

import importlib.util
from pathlib import Path

import pytest
from huggingface_hub.errors import LocalEntryNotFoundError, RemoteEntryNotFoundError

_SPEC = importlib.util.spec_from_file_location(
    "central", Path(__file__).resolve().parents[2] / "ci/simready/central.py")
central = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(central)

DS = "Robotiq-Official/simready-assets"


@pytest.mark.parametrize("title, dataset", [
    (f"[SimReady] {DS} — 2026-12-30", DS),
    (f"Remove packages from {DS}", DS),
    (f"[SimReady] {DS}-dev — 2026-12-30", f"{DS}-dev"),
    ("Collaborator request: Robotiq", None),
    (f"Fix typo in {DS} README", None),
])
def test_title_dataset(title, dataset):
    assert central.title_dataset(title) == dataset


def _raise(exc):
    def download(*_args, **_kwargs):
        raise exc
    return download


def test_listed_missing_file_is_first_submission():
    # Built without __init__, which needs an HTTP response object.
    exc = RemoteEntryNotFoundError.__new__(RemoteEntryNotFoundError)
    assert central.listed("nvidia/x", DS, download=_raise(exc)) == ""


def test_listed_unreachable_hub_fails():
    """A network failure must not read as "no submissions file" (which skips the version check)."""
    with pytest.raises(LocalEntryNotFoundError):
        central.listed("nvidia/x", DS, download=_raise(LocalEntryNotFoundError("offline")))


def test_listed_reads_the_file(tmp_path):
    f = tmp_path / "list"
    f.write_text("https://example/a.json\n")
    seen = {}

    def download(repo, path, **kwargs):
        seen.update(repo=repo, path=path, **kwargs)
        return str(f)

    assert central.listed("nvidia/x", DS, download=download) == "https://example/a.json\n"
    assert seen["path"] == f"submissions/{DS}" and seen["force_download"] is True


def test_open_prs_sorts_ours_unnamed_and_others():
    from types import SimpleNamespace as D
    discussions = [
        D(num=1, title="Update thumbnails"),                       # ours by simready-manage's guard
        D(num=2, title=f"[SimReady] {DS} — 2026-12-30"),           # ours by title
        D(num=3, title="[SimReady] Other-OEM/assets — 2026-12-30"),  # another OEM's: ignored
        D(num=4, title="Add enphase/simready-assets: 1 asset"),    # names no dataset
    ]
    assert central.open_prs("nvidia/x", DS, discussions=discussions, guard=(1, "url")) == [
        "OPEN #1 Update thumbnails",
        f"OPEN #2 [SimReady] {DS} — 2026-12-30",
        "UNNAMED #4 Add enphase/simready-assets: 1 asset",
    ]
