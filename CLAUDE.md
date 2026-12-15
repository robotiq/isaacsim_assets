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
  `uv run --no-project --with numpy --with 'scipy>=1.14' --with trimesh --with rtree --with networkx --with pytest --with usd-core --with torch python -m pytest tests/unit`
  (keep that list in step with the workflow).
- **Runtime tests and stamps:**
  - Use Isaac's Python (`<isaacsim>/python.sh`), with `env -u PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` when a
    ROS environment is sourced.
  - Stamp one scope at a time, in the background; a run takes minutes per gripper.
  - Run nothing else memory-hungry (another Isaac session, a build) while stamping; re-run a run that was killed. Commit the stamps last, as `ci: runtime stamps`, after the final rebase.
  - Run `ci/runtime/verify.py --base origin/main --head HEAD` before pushing.
- **Stacked PRs:**
  - Rebase the whole stack in one pass with `git rebase --update-refs`. Drop the old stamp commits and stamp again
    bottom up.
  - Force-push only with the developer's approval, and with `--force-with-lease` on the tip you last saw.
  - Merge a stack through `merge-async` on its top PR (see CONTRIBUTING.md).
- **Generated layers:** change the generator in `devel_helpers/` and run it again. A test that reads a layer
  should fail if the layer and the generator disagree.
