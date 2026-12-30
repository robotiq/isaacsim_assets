#!/usr/bin/env python3
"""Queries on SimReady Central (the Hugging Face dataset nvidia/simready-central-library) for submit.sh.

    central.py open-prs <central repo> <dataset>   # open submission pull requests for <dataset>
    central.py listed <central repo> <dataset>     # the dataset's submissions file

open-prs prints `OPEN #<n> <title>` for each pull request that changes the dataset's submissions file
(simready-manage's own guard, whatever the title) or whose title names the dataset, and
`UNNAMED #<n> <title>` for an open pull request whose title names no dataset, which may be anyone's.
listed prints the file, or nothing when the dataset has never been submitted. Both exit 1 when the
Hub cannot be read: a failure must never look like "nothing open" or "first submission".

Runs in the SimReady venv (huggingface_hub, simready-manage); the title matching needs neither.
"""

import argparse
import re
import sys

# simready-manage submit opens "[SimReady] <dataset> — <date>"; NVIDIA's removal flow opens
# "Remove packages from <dataset>".
_DATASET_IN_TITLE = re.compile(r"^\[SimReady\] (\S+) |^Remove packages from (\S+)$")


def title_dataset(title: str) -> str | None:
    """The dataset a submission or removal pull request's title names, or None."""
    m = _DATASET_IN_TITLE.match(title.strip())
    return (m.group(1) or m.group(2)) if m else None


def open_prs(repo: str, dataset: str, discussions=None, guard=None) -> list[str]:
    """The open-prs lines; discussions (open pull requests) and guard (simready-manage's hit) are for tests."""
    if discussions is None:
        from huggingface_hub import HfApi
        from simready.manage.backends.hf_central_index_backend import HFCentralIndexBackend

        guard = HFCentralIndexBackend(f"https://huggingface.co/datasets/{repo}").find_open_submission_pr(dataset)
        discussions = HfApi().get_repo_discussions(repo, repo_type="dataset", discussion_type="pull_request",
                                                   discussion_status="open")
    lines = []
    for d in discussions:
        named = title_dataset(d.title)
        if named == dataset or (guard and d.num == guard[0]):
            lines.append(f"OPEN #{d.num} {d.title}")
        elif named is None:
            lines.append(f"UNNAMED #{d.num} {d.title}")
    return lines


def listed(repo: str, dataset: str, download=None) -> str:
    """The submissions file, or "" when it does not exist; any other failure raises."""
    from huggingface_hub import hf_hub_download
    from huggingface_hub.errors import RemoteEntryNotFoundError

    download = download or hf_hub_download
    try:
        # force_download: with a cached copy, a failed request would otherwise return the stale list.
        path = download(repo, f"submissions/{dataset}", repo_type="dataset", force_download=True)
    except RemoteEntryNotFoundError:
        return ""
    with open(path) as f:
        return f.read()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("query", choices=["open-prs", "listed"])
    parser.add_argument("repo")
    parser.add_argument("dataset")
    args = parser.parse_args()
    try:
        if args.query == "open-prs":
            print("\n".join(open_prs(args.repo, args.dataset)))
        else:
            print(listed(args.repo, args.dataset), end="")
    except Exception as e:  # noqa: BLE001 - reported to submit.sh as a failed query
        print(f"{args.query}: {type(e).__name__}: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
