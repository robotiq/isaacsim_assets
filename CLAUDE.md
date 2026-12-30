# CLAUDE.md

Read [CONTRIBUTING.md](CONTRIBUTING.md) first: its rules apply to every change. This file adds what an agent
working here needs on top.

- **Public repository.** Before committing, pushing, or posting an issue, PR or comment, sweep the text for
  internal information: see "Writing for a public repository" in CONTRIBUTING.md. Never post to GitHub or to
  Hugging Face without the developer's approval.
- **Layout:**
  - `grippers/<Gripper>/`: assets. The root `.usda` holds the variant sets; `payloads/` holds the layers;
    `parts/` holds the baked meshes (LFS).
  - `devel_helpers/`: the layer generators.
  - `tests/unit`: unit tests, no Isaac.
  - `tests/runtime`: Isaac Sim tests.
  - `ci/runtime`: the stamp gate.
  - `ci/simready`: SimReady submission. The project skill `.claude/skills/submit-simready` runs it.
- **Unit tests:** `python -m pytest tests/unit`, with the packages from `.github/workflows/tactile-unit.yml`. With
  uv, for example:
  `uv run --no-project --with numpy --with 'scipy>=1.14' --with trimesh --with rtree --with networkx --with pytest --with usd-core --with pillow --with huggingface_hub --with torch python -m pytest tests/unit`
  (keep that list in step with the workflow). The workflow's
  `pip install -e grippers/tactile_sensors` isn't needed locally: `tests/unit/conftest.py` puts the package on
  `sys.path`.
- **Runtime tests and stamps:**
  - Use Isaac's Python (`<isaacsim>/python.sh`), with `env -u PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` when a
    ROS environment is sourced. Source `<isaacsim>/setup_ros_env.sh` before stamping, as CONTRIBUTING.md says, and
    check the run reports 0 skipped.
  - Stamp one scope at a time, in the background; a run takes minutes per gripper.
  - Run nothing else memory-hungry (another Isaac session, a build) while stamping. Re-run a run that was killed.
  - Commit the stamps last, as `ci: runtime stamps`, after the final rebase.
  - Run `ci/runtime/verify.py --base origin/main --head HEAD` before pushing.
- **Stacked PRs:**
  - Rebase the whole stack in one pass with `git rebase --update-refs`. Then, bottom up, run
    `ci/runtime/verify.py --base $(git merge-base origin/main HEAD) --head HEAD` on each PR and stamp again only the
    scopes it reports. A stamp covers file content, so the others stay valid.
  - Force-push only with the developer's approval, and with `--force-with-lease` on the tip you last saw.
  - Merge a stack through `merge-async` on its top PR (see CONTRIBUTING.md).
- **Generated files:** generators live in `devel_helpers/` and `grippers/tactile/`; a generated file names its
  generator in its header. Change the generator and run it again; never edit its output by hand. The goal is a
  test that fails when a generated file and its generator disagree; not every generator has one yet.
