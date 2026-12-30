# Contributing

This repository is public. Everything committed here is public: files, commit messages, branch names, issues and
PR text.

## Setup

- Install [Git LFS](https://git-lfs.com) before cloning. [`.gitattributes`](.gitattributes) lists what is stored in
  LFS; the `.usda` files are plain text.
- The runtime tests need an NVIDIA RTX GPU and Isaac Sim at a version listed in `ci/runtime/scopes.json`
  (`isaac_sim_versions`): the stamp gate rejects any other. The unit tests need neither.
- In a shell that has ROS 2 sourced, ROS's `PYTHONPATH` makes pytest auto-load ROS plugins that fail to import. Run
  pytest, unit or runtime, with `env -u PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ...`.

## Issues, branches and PRs

- Every change starts from a GitHub issue. Name the branch `issue-<n>/<short-slug>`. A docs-only change may skip
  the issue: name its branch `docs/<short-slug>`.
- One concern per PR. Split a large change into a stack of PRs, each based on the one below it. The PR text says
  which part of the stack it is and what each part depends on.
- Fill the PR description so a reviewer doesn't have to rebuild the context. Cover:
  - what changed and why;
  - the source of every physical value (see [Physical data](#physical-data));
  - which tests ran and their results;
  - what is left for follow-up issues.
- `main` is protected by a merge queue, and PRs merge with merge commits. To merge a stack, request the merge of
  its top PR: GitHub's asynchronous merge (`PUT /repos/{owner}/{repo}/pulls/{n}/merge-async`) merges the PRs below
  it too. `gh pr merge` and the GraphQL enqueue refuse stacked PRs.

## Commits

- Prefix the title: `feat:`, `fix:`, `test:`, `docs:`, `chore:`, `ci:`.
- Make the body a short list of what the commit does and why. Reference the issue (`Refs #n`, or `Closes #n` on the
  commit that resolves it).
- Before anyone reviews a PR, fold fixes into the commits they belong to.
- Once a reviewer has commented or approved, add new commits on top and don't rewrite the commits they read. A round
  of small review fixes goes in one commit, with one bullet per fix. Two rewrites stay allowed after review, as long
  as the reviewed and review-fix commits are kept: rebasing onto `main` (or onto the PR below in a stack), and
  replacing the `ci: runtime stamps` commit.
- Runtime stamps go in their own last commit, `ci: runtime stamps` (see below).

## Tests

### Unit tests (no Isaac Sim)

`tests/unit` covers the tactile model, the mass-property helpers and the part meshes. Install the packages that
`.github/workflows/tactile-unit.yml` installs, then run:

```bash
python -m pytest tests/unit
```

CI runs them in the merge queue and on `main`.

### Runtime tests and stamps (Isaac Sim)

The runtime tests (`tests/runtime`, see [its README](tests/runtime/README.md)) simulate the grippers in Isaac Sim,
so CI can't run them. Instead, CI requires a stamp for each gripper the PR touches. The stamp records that the tests
passed on the exact content being merged. [`ci/runtime/README.md`](ci/runtime/README.md) explains the gate.

- **Stamp after your last rebase**, one gripper at a time:
  `ci/runtime/stamp.py --scope Robotiq_2F_85 --isaacsim <install>`.
- Then check with `ci/runtime/verify.py --base origin/main --head HEAD`.
- A stamp covers the content of the gripper's files, not a commit. A rebase that doesn't change those files keeps
  it valid. A merge to `main` that touches shared code (`tests/runtime`, the scene, the tactile code) changes every
  scope's hash, so every open PR has to stamp again.
- Isaac Sim needs a lot of memory, and a run can be killed with no test failure. Before stamping, close
  memory-hungry programs such as virtual machines, other Isaac Sim sessions and large builds, and stamp one gripper
  at a time. If a run is killed anyway, re-run it. Don't change a test to get past it.
- The ROS 2 tests (`test_gripper_ros2`) need a system ROS 2 under `/opt/ros` and Isaac's ROS 2 bridge environment.
  Without them they are skipped, and the gate still accepts the stamp. So source `<isaacsim>/setup_ros_env.sh`
  before `stamp.py`, with `ROS_DISTRO` unset (it adds Isaac's ROS libraries only then), and check that the run
  reports 0 skipped.

### Writing tests

- **No test may depend on real time:** no sleeps, short timeouts or elapsed-time bounds. Wait on the simulation's
  state, and use timeouts only as generous caps against a hang.
- **A simulation case that passes or fails from run to run** gets
  `pytest.mark.xfail(reason="... (#<issue>)", strict=False)` and an issue. Never loosen its bound quietly.
- **Baselines** (`tests/runtime/fixed_cubes`, `fixed_cylinders`, `pushers`) are re-recorded with
  `--record-baseline`. The PR says why the recorded values moved, and by how much.
- **Before you write a helper**, look for it in trimesh, scipy or `pxr`, and in `devel_helpers/`. The test
  dependencies already cover plane sections, flat faces and their outlines, circle and sphere fits, signed distance,
  and rigid transforms.

## Assets

- **Generated layers:**
  - Some layers are written by a generator in `devel_helpers/`, for example `gen_hande_layers.py` and
    `gen_hande_c10_layers.py`.
  - Edit the generator, then run it again; don't edit those layers by hand. Each generator's docstring lists the
    files it writes.
  - `parts/` holds the baked meshes (LFS). Some are written by `gen_*_parts.py` or `gen_*_colliders.py`: run those
    again rather than editing the meshes.
  - Some layers are written by `grippers/tactile/generate_tactile_zones.py`. A generated file names its generator
    in its header.
- **Left and right parts:** a right part is the left one turned 180° about the gripper axis, as in the CAD
  assembly, not mirrored. The 2F-140's parts are checked vertex by vertex
  (`tests/unit/test_2f140_finger_geometry.py`). The mass test's left/right check (`_check_pair`) can't tell a
  turned part from a mirrored one.
- **Smoke test** a significant asset change, at the author's discretion: open two or three variants in Isaac Sim and
  play them.
  - The variant sets (Fingertip, Physics, …) are on the root prim, for example `/Robotiq_2F_140`.
  - The fingers are driven by the drive target of the actuated joint, for example `finger_joint`.

### Physical data

- **Mass properties** match the modelled geometry: the gripper alone, with no coupling unless the coupling is
  modelled. Product sheets often include the coupling, so they can be heavier.
- **Every value names its source:** the instruction manual, Robotiq's published STEP models, Robotiq's internal CAD,
  or a weighed part.
  - Prefer a public source: the manual, or a value derived from the STEP models (volumes, centres of mass,
    inertia), so that anyone can check it.
  - The internal CAD isn't public. Name it only as "the CAD", with no file names or part numbers.
  - Put the source in the generator or the layer comment.
  - `tests/runtime/test_gripper_mass.py` holds the expected totals.
  - A weighed value wins over the CAD; say so where it is used.

## Duplication

Keep one source for each fact, value and piece of logic. That covers code, constants, test setup, data, and
documentation. Duplication drifts: two copies that agree today disagree after the next edit.

- **Reuse before you write.** Look in `devel_helpers/`, the tests' shared modules, and the libraries the repo already
  depends on (trimesh, scipy, `pxr`).
- **Derive instead of copying.** Write repeated USD from a generator rather than by hand. Compute a value from its
  source rather than pasting it. Link to a doc rather than restating it.
- **Accepted exceptions:**
  - Generated output, such as the left and right parts or the layers a generator writes. The generator is the
    source. The goal is a test that checks the copies agree; not every generator has one yet.
  - Deliberate trade-offs. Sometimes removing a duplicate would mean a breaking change (a renamed prim, attribute or
    file path that users' scenes reference), or more coupling than the duplicate costs. Keep the duplicate then, and
    say why in the PR.

## Writing for a public repository

- **Publish only what is already public.** No internal ticket keys, part or drawing numbers, internal file paths,
  firmware internals, undocumented protocol details, or unannounced products. Cite public sources (the instruction
  manual, the STEP models) where they hold the value.
- **Comments describe the code as it is.** History and before/after go in the commit message and the PR
  description.
- **Comment only what the code can't say:** a unit, a source for a number, a constraint, or why an alternative was
  rejected.
