#!/usr/bin/env bash
# Submit Robotiq grippers to the NVIDIA SimReady Catalog in one run.
#
# Wraps NVIDIA's `simready-manage submit` with the checks we learned to run
# BEFORE anything is uploaded (an upload burns an immutable Hugging Face commit
# and the catalog's own checks only fail after publication):
#
#   1. the grippers exist and are committed (submissions come from a commit)
#   2. no Kit/system MDL reference (`@OmniPBR.mdl@`): NVIDIA's content audit
#      rejects a referenced file that is not in the package
#   3. the standard thumbnail is 256x256 RGB on a black background and matches its
#      transparent render (ci/simready/thumbnail_black_bg.py --check)
#      (REVIEW.004)
#   4. `simready-validate --profile Robot-Gripper` reports 0 blocking failures
#   5. no submission pull request is already open for the dataset on SimReady
#      Central (only one may be open at a time, so all grippers go in ONE run /
#      ONE pull request)
#   6. the version is not already listed for any of the grippers
#   7. the Hugging Face token can write to the dataset's organisation (a
#      read-only token would only fail at the first upload, after the benchmark)
#
# then stages each gripper (stage_package.sh), deletes every file type the
# catalog's package scan rejects (SCAN.004), and runs `simready-manage submit`
# for all of them: validation, the Isaac Sim benchmark, packaging with a bill of
# materials, the Hugging Face upload and the pull request on the SimReady Central
# dataset (nvidia/simready-central-library). It never merges.
#
# Usage:
#   ci/simready/submit.sh [options] GRIPPER [GRIPPER ...]
#     GRIPPER: folder name under grippers/, e.g. Robotiq_2F_85
#
# Options:
#   --version YYYY.MM.DD   asset version (default: today). simready-manage
#                          appends _NN. Use a new date for a changed asset.
#   --dry-run              run every check and stage, but do not submit
#   --no-pr                upload, but do not open the pull request
#   --allow-nonblack-thumbnail  downgrade check 3 to a warning
#
# Environment:
#   SIMREADY_DIR   the directory NVIDIA's one-time setup filled (.venv-submit,
#                  .venv-isaac, workspace/project_config.toml). Required.
#   OEM_CONTACT    contact written into the pull request (default: Robotiq's
#                  shared inbox, below; never a personal address)
#   COMMIT_AUTHOR_NAME / COMMIT_AUTHOR_EMAIL  Signed-off-by identity
#                  (default: git config user.name / user.email)
#   ISAAC_LOCK     path to isaac_lock.sh; when present, the benchmark queues for
#                  the single Isaac Sim instead of starting next to another one.
#
# Hugging Face credentials come from `hf auth login` (~/.cache/huggingface): the
# same login uploads the packages and opens the pull request.
# See ci/simready/README.md for the full procedure.
set -euo pipefail

DATASET="Robotiq-Official/simready-assets"
CENTRAL_REPO="nvidia/simready-central-library"
CENTRAL="https://huggingface.co/datasets/$CENTRAL_REPO"
PROFILE="Robot-Gripper"
LICENSE_ID="cc-by-4.0"
OEM_ORG="Robotiq"
ALLOWED_EXT='usd|usda|usdc|png|jpg|jpeg|exr|glb|m4a|mp3|wav|mdl|toml|json|txt|csv|ies'

VERSION="$(date +%Y.%m.%d)"
DRY_RUN=0 OPEN_PR=1 ALLOW_THUMB=0
GRIPPERS=()
while [ "$#" -gt 0 ]; do
  case "$1" in
    --version) VERSION="$2"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    --no-pr) OPEN_PR=0; shift ;;
    --allow-nonblack-thumbnail) ALLOW_THUMB=1; shift ;;
    -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0 ;;
    -*) echo "unknown option: $1" >&2; exit 2 ;;
    *) GRIPPERS+=("$1"); shift ;;
  esac
done

REPO="$(git rev-parse --show-toplevel)"
cd "$REPO"
fail=0
err()  { echo "  FAIL: $*" >&2; fail=1; }
warn() { echo "  WARN: $*" >&2; }
step() { echo; echo "== $* =="; }

[ "${#GRIPPERS[@]}" -gt 0 ] || { echo "no gripper given (e.g. Robotiq_2F_85)" >&2; exit 2; }
[[ "$VERSION" =~ ^[0-9]{4}\.[0-9]{2}\.[0-9]{2}(_[0-9]{2})?$ ]] || { echo "bad --version '$VERSION' (YYYY.MM.DD)" >&2; exit 2; }
[ -n "${SIMREADY_DIR:-}" ] || { echo "SIMREADY_DIR is not set (see ci/simready/README.md, one-time setup)" >&2; exit 2; }
[ -d "$SIMREADY_DIR" ] || { echo "SIMREADY_DIR=$SIMREADY_DIR is not a directory" >&2; exit 2; }
# Absolute: step 9 runs simready-manage from $SIMREADY_DIR/workspace, where a relative
# path would no longer resolve the project config or the staged folders.
SIMREADY_DIR="$(realpath "$SIMREADY_DIR")"
VENV="$SIMREADY_DIR/.venv-submit"
CONFIG="$SIMREADY_DIR/workspace/project_config.toml"
[ -x "$VENV/bin/simready-manage" ] || { echo "no simready-manage in $VENV (one-time setup not done?)" >&2; exit 2; }
[ -f "$CONFIG" ] || { echo "missing $CONFIG" >&2; exit 2; }
PY="$VENV/bin/python"

step "1. grippers present and committed"
for g in "${GRIPPERS[@]}"; do
  if [ ! -f "grippers/$g/$g.usda" ]; then err "grippers/$g/$g.usda not found"; continue; fi
  if [ -n "$(git status --porcelain -- "grippers/$g")" ]; then
    err "grippers/$g has uncommitted changes: submit from a commit (normally origin/main)"
  fi
done
echo "  HEAD $(git rev-parse --short HEAD) ($(git rev-parse --abbrev-ref HEAD))"
[ "$(git rev-parse HEAD)" = "$(git rev-parse origin/main 2>/dev/null || echo none)" ] \
  || warn "HEAD is not origin/main: the catalog will get exactly this commit's assets"

step "2. no Kit/system MDL references"
for g in "${GRIPPERS[@]}"; do
  hits=$(grep -rlE 'sourceAsset *= *@[A-Za-z]' "grippers/$g" --include='*.usda' --include='*.usd' 2>/dev/null || true)
  if [ -n "$hits" ]; then err "$g references an MDL from Kit's search path (e.g. @OmniPBR.mdl@): $hits"; else echo "  $g: ok"; fi
done

step "3. thumbnail (256x256, black background, built from its transparent render)"
for g in "${GRIPPERS[@]}"; do
  if out=$("$PY" ci/simready/thumbnail_black_bg.py --check "grippers/$g" 2>&1); then echo "  $g: ok"
  elif [ "$ALLOW_THUMB" = 1 ]; then warn "$g: $out (allowed by flag)"
  else err "$g: $out (REVIEW.004)"; fi
done

step "4. simready-validate --profile $PROFILE (0 blocking)"
for g in "${GRIPPERS[@]}"; do
  # simready-validate 2026.10 refuses to write over an existing (empty) file.
  outdir=$(mktemp -d); out="$outdir/results.json"
  "$VENV/bin/simready-validate" --profile "$PROFILE" --output "$out" "grippers/$g/$g.usda" >/dev/null 2>&1 || true
  "$PY" - "$out" "$g" <<'PY' || fail=1
import json, sys
try:
    info = next(iter(json.load(open(sys.argv[1])).values()))
except Exception as e:
    print(f"  FAIL: {sys.argv[2]}: validation produced no results ({e})", file=sys.stderr); sys.exit(1)
fs = info["features_summary"]
blocking = [n for n, f in fs.items() if not f.get("passed") and f.get("blocking_failure")]
if blocking:
    print(f"  FAIL: {sys.argv[2]}: blocking features {blocking}", file=sys.stderr); sys.exit(1)
print(f"  {sys.argv[2]}: profile {info.get('profile_version')}, {len(fs)} features, 0 blocking")
PY
  rm -rf "$outdir"
done

step "5. no open submission pull request for $DATASET"
open_prs=$("$PY" ci/simready/central.py open-prs "$CENTRAL_REPO" "$DATASET") || open_prs="?"
if [ "$open_prs" = "?" ]; then err "could not list the open pull requests of $CENTRAL_REPO (hf auth login?)"
else
  ours=$(sed -n 's/^OPEN //p' <<<"$open_prs"); others=$(sed -n 's/^UNNAMED //p' <<<"$open_prs")
  [ -z "$others" ] || warn "open pull requests that name no dataset (check they are not ours): $(tr '\n' ';' <<<"$others")"
  if [ -n "$ours" ]; then err "already open: $ours (only one may be open: wait until it is merged or closed)"
  else echo "  none"; fi
fi

step "6. version $VERSION not already listed"
read_ok=1
listed=$("$PY" ci/simready/central.py listed "$CENTRAL_REPO" "$DATASET") \
  || { err "could not read submissions/$DATASET from $CENTRAL_REPO"; read_ok=0; listed=""; }
if [ -n "$listed" ]; then
  ids=$(for u in $listed; do curl -fsSL "$u" 2>/dev/null | "$PY" -c 'import json,sys; print(json.load(sys.stdin).get("package_id",""))' 2>/dev/null; done)
  for g in "${GRIPPERS[@]}"; do
    if grep -qiE "\.${g}\.${VERSION//./\\.}(_[0-9]{2})?$" <<<"$ids"; then err "$g $VERSION is already listed: use a new --version"; fi
  done
  echo "  listed now:"; sed 's/^/    /' <<<"$ids"
elif [ "$read_ok" = 1 ]; then
  echo "  no submission file yet (first submission)"
fi

step "7. Hugging Face token can write to ${DATASET%%/*}"
"$PY" - "${DATASET%%/*}" <<'PY' || fail=1
import sys
from huggingface_hub import HfApi
org = sys.argv[1]
try:
    who = HfApi().whoami()
except Exception as e:
    print(f"  FAIL: no usable Hugging Face login ({type(e).__name__}): run `hf auth login`", file=sys.stderr); sys.exit(1)
token = who.get("auth", {}).get("accessToken", {})
role = token.get("role")
in_org = {o.get("name"): o.get("roleInOrg") for o in who.get("orgs", [])}
if role == "fineGrained":
    ok = any(s.get("entity", {}).get("name") == org and "repo.write" in s.get("permissions", [])
             for s in (token.get("fineGrained") or {}).get("scoped", []))
else:  # a classic write or OAuth token writes wherever the account can
    ok = role != "read" and in_org.get(org) in ("admin", "write", "contributor")
if not ok:
    print(f"  FAIL: {who.get('name')}'s {role} token cannot write to {org} "
          f"(org role: {in_org.get(org)}); log in with a token that has repo.write there", file=sys.stderr); sys.exit(1)
print(f"  {who.get('name')}: {role} token, {org} role {in_org.get(org)}")
PY

[ "$fail" = 0 ] || { echo; echo "Preflight failed: nothing was staged or uploaded." >&2; exit 1; }

step "8. stage + strip (SCAN.004)"
STAGE="$SIMREADY_DIR/submit/$VERSION"
rm -rf "$STAGE"; mkdir -p "$STAGE"
DIRS=()
for g in "${GRIPPERS[@]}"; do
  bash ci/simready/stage_package.sh "grippers/$g" "$g.usda" "$STAGE" >/dev/null
  removed=$(find "$STAGE/$g" -type f | grep -viE "\.($ALLOWED_EXT)$" || true)
  [ -n "$removed" ] && xargs -d '\n' rm -f <<<"$removed"
  find "$STAGE/$g" -type d -empty -delete
  echo "  $g -> $STAGE/$g (removed $(grep -c . <<<"$removed" || true) non-package file(s))"
  [ -n "$removed" ] && sed "s#^$STAGE/$g/#      #" <<<"$removed"
  DIRS+=("$STAGE/$g")
done

if [ "$DRY_RUN" = 1 ]; then echo; echo "Dry run: all checks passed and $STAGE is staged. Nothing was uploaded."; exit 0; fi

step "9. simready-manage submit (validate, benchmark, package, upload$([ "$OPEN_PR" = 1 ] && echo ', pull request'))"
CONTACT="${OEM_CONTACT:-Robotiq <github@robotiq.com>}"
AUTHOR_NAME="${COMMIT_AUTHOR_NAME:-$(git config user.name)}"
AUTHOR_EMAIL="${COMMIT_AUTHOR_EMAIL:-$(git config user.email)}"
URL_FILE="$SIMREADY_DIR/submission-$VERSION.txt"
pr_args=()
[ "$OPEN_PR" = 1 ] && pr_args=(--central-index-repo "$CENTRAL" --central-index-branch main --open-pr
                                --oem-org "$OEM_ORG" --oem-contact "$CONTACT")
cmd=(bash -c 'source "$0/bin/activate" && cd "$1" && shift 2 && exec simready-manage "$@"'
     "$VENV" "$SIMREADY_DIR/workspace" _
     --project-config "$CONFIG" submit "${DIRS[@]}"
     --hf-dataset "$DATASET" --profile "$PROFILE" --asset-version "$VERSION" --license "$LICENSE_ID"
     --commit-author-name "$AUTHOR_NAME" --commit-author-email "$AUTHOR_EMAIL"
     --url-file "$URL_FILE" "${pr_args[@]}")
LOCK="${ISAAC_LOCK:-$HOME/robotiq/devel/isaac-lock/isaac_lock.sh}"
if [ -x "$LOCK" ]; then
  echo "  queueing for Isaac via $LOCK (the benchmark starts its own Isaac Sim)"
  "$LOCK" run --wait --label "SimReady submit $VERSION: ${GRIPPERS[*]}" -- "${cmd[@]}"
else
  "${cmd[@]}"
fi
# simready-manage only logs a warning when it cannot open the pull request, and exits 0.
if [ "$OPEN_PR" = 1 ]; then
  if ! prs=$("$PY" ci/simready/central.py open-prs "$CENTRAL_REPO" "$DATASET"); then
    echo "WARN: could not check for the pull request: look at $CENTRAL/discussions before submitting again" >&2
  else
    opened=$(sed -n 's/^OPEN //p' <<<"$prs")
    [ -n "$opened" ] || { echo "FAIL: the packages are uploaded but no pull request is open on $CENTRAL_REPO" >&2; exit 1; }
    echo "Pull request: $opened"
  fi
fi
echo
echo "URLs: $URL_FILE"
echo "Next: fill the pull request's 'Notes for reviewers' (see ci/simready/README.md). Never merge it: NVIDIA does."
