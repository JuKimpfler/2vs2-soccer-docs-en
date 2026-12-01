#!/usr/bin/env python3
"""Advanceiert den Docs-Sync-State nach dem Merge eines [docs-sync]-Pull-Requests."""

import json
import os
import re
import subprocess
import sys
from pathlib import Path

STATE_PATH = Path(".doc-sync/state.json")
META_PATTERN = re.compile(r"<!--\s*DOCS_SYNC_META\s*(\{.*?\})\s*-->", re.DOTALL)


def load_state():
    if STATE_PATH.exists():
        return json.loads(STATE_PATH.read_text(encoding="utf-8"))
    return {"last_synced_at": {}, "last_synced_shas": {}, "last_attempt_at": None}


def main():
    event_path = os.environ.get("GITHUB_EVENT_PATH")
    if not event_path:
        print("FEHLER: GITHUB_EVENT_PATH fehlt.", file=sys.stderr)
        sys.exit(1)

    event = json.loads(Path(event_path).read_text(encoding="utf-8"))
    body = (event.get("pull_request") or {}).get("body") or ""
    match = META_PATTERN.search(body)
    if not match:
        print("FEHLER: Kein DOCS_SYNC_META-Block im PR-Body gefunden. State wurde NICHT advanceiert.", file=sys.stderr)
        sys.exit(1)

    meta = json.loads(match.group(1))
    state = load_state()
    for key in ("teensy_code", "esp32_code"):
        sha = meta.get(f"{key}_last_commit")
        committed_at = meta.get(f"{key}_last_committed_at")
        if sha:
            state.setdefault("last_synced_shas", {})[key] = sha
        if committed_at:
            state.setdefault("last_synced_at", {})[key] = committed_at

    STATE_PATH.parent.mkdir(parents=True, exist_ok=True)
    STATE_PATH.write_text(json.dumps(state, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    shas = state.get("last_synced_shas", {})
    summary = " ".join(f"{key}={str(value)[:8]}" for key, value in shas.items())
    subprocess.run(["git", "config", "user.name", "github-actions[bot]"], check=True)
    subprocess.run(["git", "config", "user.email", "github-actions[bot]@users.noreply.github.com"], check=True)
    subprocess.run(["git", "add", str(STATE_PATH)], check=True)
    subprocess.run(["git", "commit", "-m", f"[docs-sync] state nach Merge advanceiert ({summary})"], check=True)
    subprocess.run(["git", "push", "origin", "HEAD"], check=True)
    print(f"State advanceiert: {summary}")


if __name__ == "__main__":
    main()
