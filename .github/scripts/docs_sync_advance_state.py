#!/usr/bin/env python3
"""Advanceiert den Docs-Sync-State nach dem Merge eines [docs-sync]-Pull-Requests."""

import json
import os
import re
import subprocess
import sys
from datetime import datetime
from pathlib import Path

STATE_PATH = Path(".doc-sync/state.json")
META_PATTERN = re.compile(r"<!--\s*DOCS_SYNC_META\s*(\{.*?\})\s*-->", re.DOTALL)
PROJECTS = ("teensy_code", "esp32_code")


def load_state():
    if STATE_PATH.exists():
        return json.loads(STATE_PATH.read_text(encoding="utf-8"))
    return {"last_synced_at": {}, "last_synced_shas": {}, "last_attempt_at": None}


def parse_ts(value):
    return datetime.fromisoformat(value.replace("Z", "+00:00"))


def pr_context():
    event_path = os.environ.get("GITHUB_EVENT_PATH")
    if event_path:
        event = json.loads(Path(event_path).read_text(encoding="utf-8"))
        body = (event.get("pull_request") or {}).get("body") or ""
        number = (event.get("pull_request") or {}).get("number")
        if body:
            return body, number

    pr_number = os.environ.get("PR_NUMBER")
    repo = os.environ.get("GITHUB_REPOSITORY")
    if pr_number and repo:
        result = subprocess.run(
            ["gh", "api", f"repos/{repo}/pulls/{pr_number}", "--jq", ".body"],
            capture_output=True,
            text=True,
            check=True,
        )
        return result.stdout, int(pr_number)

    print("FEHLER: Weder GITHUB_EVENT_PATH noch PR_NUMBER verfuegbar.", file=sys.stderr)
    sys.exit(1)


def close_docs_sync_issues(pr_number):
    repo = os.environ.get("GITHUB_REPOSITORY")
    if not repo:
        return
    listing = subprocess.run(
        ["gh", "api", f"repos/{repo}/issues", "-X", "GET",
         "-f", "labels=docs-sync", "-f", "state=open", "-f", "per_page=50",
         "--jq", r'[.[] | select(.pull_request == null) | "\(.number)|\(.title)"]'],
        capture_output=True,
        text=True,
    )
    if listing.returncode != 0 or not listing.stdout.strip():
        return
    for line in listing.stdout.strip().splitlines():
        issue_number, _, issue_title = line.partition("|")
        subprocess.run(
            ["gh", "issue", "close", issue_number, "--repo", repo,
             "--comment", (
                 f"Der zugehoerige [docs-sync]-PR #{pr_number} wurde gemerged. "
                 f"Issue „{issue_title}“ geschlossen, damit der naechste Sync-Lauf nicht blockiert wird."
             )],
            check=False,
        )
        print(f"Issue #{issue_number} geschlossen.")


def main():
    body, pr_number = pr_context()
    match = META_PATTERN.search(body)
    if not match:
        print("FEHLER: Kein DOCS_SYNC_META-Block im PR-Body gefunden. State wurde NICHT advanceiert.", file=sys.stderr)
        sys.exit(1)

    meta = json.loads(match.group(1))
    state = load_state()
    changed = False
    for key in PROJECTS:
        sha = meta.get(f"{key}_last_commit")
        committed_at = meta.get(f"{key}_last_committed_at")
        if not committed_at:
            continue
        current = state.get("last_synced_at", {}).get(key)
        if current and parse_ts(committed_at) <= parse_ts(current):
            continue
        if sha:
            state.setdefault("last_synced_shas", {})[key] = sha
        state.setdefault("last_synced_at", {})[key] = committed_at
        changed = True

    if not changed:
        print("State ist bereits aktuell - nichts zu tun.")
        if pr_number:
            close_docs_sync_issues(pr_number)
        return

    STATE_PATH.parent.mkdir(parents=True, exist_ok=True)
    STATE_PATH.write_text(json.dumps(state, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    subprocess.run(["git", "config", "user.name", "github-actions[bot]"], check=True)
    subprocess.run(["git", "config", "user.email", "github-actions[bot]@users.noreply.github.com"], check=True)
    subprocess.run(["git", "add", str(STATE_PATH)], check=True)
    diff = subprocess.run(["git", "status", "--porcelain", "--", str(STATE_PATH)], capture_output=True, text=True, check=True).stdout.strip()
    if not diff:
        print("State unveraendert - kein Commit noetig.")
        if pr_number:
            close_docs_sync_issues(pr_number)
        return

    shas = state.get("last_synced_shas", {})
    summary = " ".join(f"{key}={str(value)[:8]}" for key, value in shas.items())
    subprocess.run(["git", "commit", "-m", f"[docs-sync] state nach Merge advanceiert ({summary})"], check=True)
    subprocess.run(["git", "push", "origin", "HEAD:main"], check=True)
    print(f"State advanceiert: {summary}")
    if pr_number:
        close_docs_sync_issues(pr_number)


if __name__ == "__main__":
    main()
