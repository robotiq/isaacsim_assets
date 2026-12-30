# SimReady: validate → submit

This folder holds the tooling that **validates** the Robotiq gripper assets and
submits them to the NVIDIA SimReady Catalog. The submission itself —
packaging, the Hugging Face upload, and opening the Catalog pull request — is done
by NVIDIA's **`simready-manage submit`** (see §2); there is no separate publish
step.

The authoritative source for the submission workflow is NVIDIA's OEM guide,
[`docs/oem-asset-submission-guide.md`](https://huggingface.co/datasets/nvidia/simready-central-library/blob/main/docs/oem-asset-submission-guide.md)
in the SimReady Central dataset `nvidia/simready-central-library` on Hugging Face
(gated: contributors only, see *Access and contacts*), and its
[`submit-simready-assets`](https://huggingface.co/datasets/nvidia/simready-central-library/blob/main/.agents/skills/submit-simready-assets/SKILL.md)
skill. Everything here automates or summarizes that guide — **if the two disagree,
the guide wins.** The acceptance checks are in
[`docs/acceptance-criteria.md`](https://huggingface.co/datasets/nvidia/simready-central-library/blob/main/docs/acceptance-criteria.md);
every rejection cites an id from it (`SUB.*`, `SCAN.*`, `REVIEW.*`).

| File | Role |
|---|---|
| `summarize.py` | Renders a `simready-validate` `results.json` as a pass/fail table and gates against the baseline (`expected/<asset>.json`, one per gripper). |
| `stage_package.sh` | Copies an asset into the one intermediate folder SimReady requires (`<asset>/simready_usd/…`, NP.005), keeping the organized subfolders. Used to stage an asset before `simready-manage submit`. |
| `run_pre_submit_tests.sh` | Runs every repo test (unit, all Isaac Sim runtime tests, the ROS 2 runtime test) before a submission; must pass. |
| `submit.sh` | Preflight checks + staging + `simready-manage submit` for several grippers in one run (one pull request). `--dry-run` uploads nothing. |
| `thumbnail_black_bg.py` | Builds each gripper's standard thumbnail on a pure black background from its `_transparent` render (REVIEW.004); `--check` is the CI gate. See §3. |

## Pipeline overview

```
.github/workflows/simready-validate-pr.yml   PR gate: validates only the gripper(s) whose folder changed
                    │  calls, per gripper
                    ▼
.github/workflows/simready-validate.yml      Robot-Gripper conformance (one asset; manual + reusable)

                    ─── then, locally, for a catalog submission: ───

simready-manage submit                        validate → benchmark → package (+ bill of materials)
  (NVIDIA's tool; see §2)                        → upload to our HF dataset → open the PR on nvidia/simready-central-library
```

`simready-manage submit` **uploads the package to our Hugging Face dataset itself**
and records the resulting immutable `resolve/<commit>/…` URL in the submission — we
do not push the package to Hugging Face separately.

## 1. Validate

`simready-validate` checks the root USD against a SimReady **profile**. We validate
against **`Robot-Gripper`** — the gripper-appropriate profile. (NVIDIA confirmed
this is correct for an end-effector in NVIDIA-Omniverse/simready-central#7; the prop
`Prop-Robotics-*` profiles require a graspable line + semantic labels a gripper
isn't authored for.) Do **not** pass `--profile-version`; the newest installed
Robot-Gripper is used.

Two tool versions are in use. The submission (`submit.sh`) uses the ones NVIDIA
pins in `requirements-oem-submit.txt`, whose Robot-Gripper 4.0.0 requires Newton
runtime variants the grippers don't have yet. The PR gate (`simready-validate.yml`)
stays pinned to SimReady Foundation v2026.08.0 (Robot-Gripper 3.0.0) until they
do, so a change can pass the gate and still fail the submission preflight.

### PR validation is per gripper

`simready-validate-pr.yml` runs on every pull request. It validates the 2F-85 when
the PR changes `grippers/Robotiq_2F_85/**`, the 2F-140 when it changes
`grippers/Robotiq_2F_140/**`, the Hand-E when it changes
`grippers/Robotiq_Hand_E/**`, the Hand-E C10 when it changes `grippers/Robotiq_Hand_E_C10/**`, all of them when it changes the tooling (`ci/simready/**`,
the validate workflows), and nothing otherwise. Each gripper is gated against its
own baseline, `ci/simready/expected/<asset>.json`. Its `validate` job is the
required check. Refresh a baseline after an intended change with
`python3 ci/simready/summarize.py --update results.json` (the file is picked from
the validated asset's name) — generate it from an **in-repo (unstaged)**
validation, the same thing the gate runs, or folder-structure requirements (e.g.
`NP.005`) diverge and show up as false regressions. Manual dispatches of
`simready-validate.yml` still work and still post the `validate` commit status.

**What the PR gate's Robot-Gripper 3.0.0 requires the asset to author** — all satisfied:
`FET_031` self-contained (AA.001), `FET_033` thumbnail + nested metadata
(SR.002-003), `FET_021_ISAAC` clean-folder (RC.001), `FET_006` UsdPreviewSurface
materials (VM.PS.002), and `RB.COL.004` (a rigid body's `principalAxes` and
`diagonalInertia` must be both-or-neither authored).

## 2. Submit to the SimReady Catalog (local)

This is the only accepted submission path: the catalog requires each package to
carry a **bill of materials** and the **validation + benchmark** sidecars
(`SUB.028`, `REVIEW.001`, `REVIEW.003`), which only NVIDIA's
`simready-manage submit` produces. It runs locally because the benchmark drives
**Isaac Sim** (RTX GPU).

> **With Claude Code:** ask it to *"submit the grippers to SimReady"* (or to update
> one). The project skill [`.claude/skills/submit-simready`](../../.claude/skills/submit-simready/SKILL.md)
> loads NVIDIA's `submit-simready-assets` skill and adds the Robotiq steps below
> (tests, `submit.sh`, reviewer notes); it stops for your OK before anything is
> uploaded. Without Claude Code, follow the same steps by hand.

### Access and contacts

- **Hugging Face:** write access to the [`Robotiq-Official`](https://huggingface.co/Robotiq-Official)
  organisation (`hf auth login` with your account). The dataset
  `Robotiq-Official/simready-assets` is public and declares `license: cc-by-4.0`
  in its card (must match `--license`).
- **SimReady Central:** submissions are pull requests on the Hugging Face dataset
  `nvidia/simready-central-library`, opened with the same Hugging Face login. Its
  files are open to onboarded contributors only: request access on its page.
  The GitHub repo `NVIDIA-Omniverse/simready-central` is a read-only mirror.
- **Robotiq contact** NVIDIA has on file: the shared inbox that is `OEM_CONTACT`'s
  default in `submit.sh`; keep it that way, never a personal address.
- **NVIDIA contact** for the program: John Kosnik (`@jkosnik11` on the
  simready-central pull requests).

### One-time setup (`SIMREADY_DIR`)

Follow the OEM guide's *One-time setup* (Linux) in a directory of your choice,
exported as `SIMREADY_DIR`. It creates **two** venvs (several GB):

- `.venv-submit` (py3.12): the Foundation tier packages + `simready-manage` +
  `simready-validate`/`-package` + `simready-evaluate`/`-engine-kit` + HF CLI,
  installed from the dataset's `requirements-oem-submit.txt`. **No Isaac Sim here.**
- `.venv-isaac` (py3.12): `isaacsim[all,extscache]` at the version the guide pins
  (6.2.0.0), from `https://pypi.nvidia.com`. This is the Isaac the **benchmark**
  uses; it is independent of the Isaac Sim install the runtime tests use.
- `~/.simready-evaluate/engines.toml` pointing `isaac_sim` + `isaac_sim_newton`
  at `.venv-isaac`; `simready-evaluate --show-config` must list **both engines `[ok]`**
  (delete an older `~/.simready-benchmark/engines.toml`).
- `$SIMREADY_DIR/workspace/project_config.toml` (empty `[validate]`, so the
  installed tier profiles are used).

### Procedure

1. **Read NVIDIA's current guide** (links at the top). If it changed since this
   README, follow the guide and update this file.
2. **Pick the grippers and the version.** All grippers go in **one** run: the
   catalog allows only one open pull request per dataset. Submit the ones that
   changed since their latest listed version. Version = today's date
   `YYYY.MM.DD` (`simready-manage` appends `_NN`); a version already listed for a
   gripper cannot be reused.
3. **Run every test** from an up-to-date `main`:
   ```bash
   ci/simready/run_pre_submit_tests.sh        # --gui to watch
   ```
   Unit tests, every runtime test on Isaac Sim 6.2+ (all grippers and physics
   variants, see [`tests/runtime`](../../tests/runtime/README.md)), and the ROS 2
   runtime test in Isaac's ROS environment. It must print
   `ALL PRE-SUBMISSION TESTS PASSED` (about 25 minutes on an RTX workstation:
   150 runtime cases + 10 ROS 2 cases). Do not submit otherwise.
4. **Preflight** (nothing is uploaded):
   ```bash
   SIMREADY_DIR=<dir> ci/simready/submit.sh --dry-run Robotiq_2F_85 Robotiq_2F_140 ...
   ```
   Fails on: uncommitted gripper changes, a Kit/system MDL reference
   (`@OmniPBR.mdl@`: NVIDIA's content audit rejected that in NVIDIA-Omniverse/simready-central#15),
   a thumbnail that is not 256x256 on a **black** background (`REVIEW.004`,
   see §3), any blocking `simready-validate` failure,
   an already open pull request, a version already listed, or a Hugging Face
   token that cannot write to `Robotiq-Official`. It then stages each
   gripper (`stage_package.sh`) and deletes every file the package scan rejects
   (`SCAN.004`: only the extensions in `ALLOWED_EXT` in `submit.sh` may ship; our
   `newton/` helpers, `docs/` and `LICENSE` files are dropped from the staged
   copy, the repo is untouched).
5. **Submit:**
   ```bash
   SIMREADY_DIR=<dir> ci/simready/submit.sh Robotiq_2F_85 Robotiq_2F_140 ...
   ```
   Runs `simready-manage submit` for all of them: validation, the Isaac benchmark
   (roughly 6-15 min per gripper), packaging, the Hugging Face upload and the
   pull request on `nvidia/simready-central-library`, which keeps every earlier
   version listed and adds the new ones. The pull request's primary contact is the
   Robotiq contact above (`OEM_CONTACT` overrides); the commit author defaults to
   your git identity (`COMMIT_AUTHOR_NAME`, `COMMIT_AUTHOR_EMAIL` override).
   Where the Isaac lock (`~/robotiq/devel/isaac-lock`) is installed, the run
   queues for the GPU instead of starting next to another Isaac.
6. **Reviewer notes.** Replace the pull request's *"Notes for reviewers"*
   placeholder (and nothing else): what the asset set is, what changed per
   gripper since its previous version, that validation is 0 blocking with no
   `--skip`/`--ignore` flags, and every non-passing benchmark test with why it is
   acceptable. Failed benchmark tests do not block a submission; NVIDIA reads them.
   Known and accepted: Hand-E `display_color_response` / `preview_surface_renders`
   (waived in NVIDIA-Omniverse/simready-central#38, NVIDIA/simready-foundation#35).
   The description is the pull request's first comment on Hugging Face: edit it
   there (its menu offers *Edit*).
7. **Never merge** the pull request: NVIDIA reviews it, comments there, and
   merges or closes it. A closed one is fixed and submitted again as a new pull
   request (the same version may be reused, nothing reached the catalog).

### After the merge

Merged is not yet visible. NVIDIA publishes merged submissions on **Mondays**:
then the assets appear in Isaac Sim under **SimReady > OEMs > Robotiq-Official**
(`omniverse-content-production…/Assets/Isaac/<version>/Isaac/SimReady/OEMs/Robotiq-Official/`,
a publicly listable bucket) and on the
[SimReady Central Space](https://huggingface.co/spaces/nvidia/simready-central).
The legacy NVIDIA-built `Isaac/Robots/Robotiq/2F-85` is hidden from Isaac Sim 6.3.

### Gotchas

- **Activate `.venv-submit`** when calling `simready-manage` yourself: it shells
  out to `simready-validate` by name (`submit.sh` does this for you).
- **A ROS sourced in the shell** breaks Isaac's pytest (`No module named 'lark'`);
  `run_pre_submit_tests.sh` unsets `PYTHONPATH`, and starts Isaac's ROS
  environment as `tests/runtime/README.md` says.
- **The runtime tests need Isaac Sim 6.2+**; the helper picks the newest
  `~/isaacsim*` at 6.2 or later (`ISAAC_SIM` overrides).

## 3. Thumbnails — black background

Each gripper ships three 256×256 renders in `.thumbs/256x256/`: the standard
`<root>.usda.png`, plus `<root>.usda_light.png` and `<root>.usda_transparent.png`.
**REVIEW.004** requires the standard one on a **#000000** background. The SimReady
Foundation [thumbnail guidelines](https://github.com/NVIDIA/simready-foundation/blob/main/nv_core/sr_specs/docs/guides/thumbnail_guidelines.md)
and `simready-thumbnail --background dark` use #1A1A1A, which is rejected.

The standard thumbnail is the `_transparent` render composited over #000000, never
rendered directly:

```bash
python3 ci/simready/thumbnail_black_bg.py           # rebuild every gripper's <root>.usda.png
python3 ci/simready/thumbnail_black_bg.py --check   # verify only
```

Renders use a straight-on front orthographic view, so the logo reads at 256 px.
After a re-render (with `simready-thumbnail`, pass `--background transparent`),
replace the `_transparent` and `_light` images, then run the script. The PNGs are in
Git LFS. `--check` fails when the standard thumbnail is not black, not 256×256 RGB,
or no longer matches its `_transparent` render; `simready-validate.yml` and
`submit.sh` run it.

## Versioning model

- **Human version:** `--asset-version YYYY.MM.DD`; `submit` appends `_NN`, baked
  into the package ID
  `simready.hf.Robotiq-Official.simready-assets.<asset>.<version>`.
- **Immutable pin:** the Hugging Face commit SHA in the `resolve/<sha>/` URL. That
  URL is what SimReady Central records; a changed asset needs a new version + SHA
  once a PR is merged. While iterating (or after a rejected PR), the same version
  may be re-uploaded freely.
