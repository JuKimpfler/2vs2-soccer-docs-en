#!/usr/bin/env python3
"""Bereitet einen Docs-Sync-Lauf vor: GitLab-Aenderungen sammeln und einen Issue fuer den Copilot coding agent anlegen."""

import json
import subprocess
import sys
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timedelta, timezone
from pathlib import Path

GITLAB_HOST = "https://git.markdorf-robotics.de"
GITLAB_PROJECTS = {
    "teensy_code": {"path": "koalas/2vs2_soccer/teensy_code", "ref": "master"},
    "esp32_code": {"path": "koalas/2vs2_soccer/esp32_code", "ref": "master"},
}
GITHUB_API = "https://api.github.com"
DOCS_BRANCH = "main"
STATE_PATH = Path(".doc-sync/state.json")
LABEL = "docs-sync"
GATE_HOURS = float(__import__("os").environ.get("SYNC_GATE_HOURS", "47"))
LOOKBACK_DAYS = int(__import__("os").environ.get("SYNC_LOOKBACK_DAYS", "14"))
PER_COMMIT_DIFF_CHARS = 4000
CHUNK_CHARS = 52000
MAX_CHUNKS = 4

ISSUE_INSTRUCTIONS_DE = """
## Aufgabe

Aktualisiere die deutsche Dokumentation dieses Repos auf den Stand der oben gelisteten
GitLab-Commits (Code der 2vs2-Soccer-Roboter, Bodensee Koalas).

Regeln:
- Lies die betroffenen Stellen im Diff und im Kontext; die Doku beschreibt den echten Code - nichts erfinden.
- Bestehende Seitenstruktur, Stil und MkDocs-Material-Features beibehalten; mkdocs.yml-Navigation nur ergaenzen, wenn neue Seiten hinzukommen.
- Passe nur Doku-Inhalte unter `docs/` (und falls noetig `mkdocs.yml`) an.
- Beruehre NICHT: `.doc-sync/state.json`, `.github/`, `workflow/`.
- Erstelle einen Draft-Pull-Request:
  - Branch: `copilot/docs-sync-<datum>`
  - PR-Titel beginnt mit `[docs-sync] `
  - PR-Body: kurze Zusammenfassung der Doku-Aenderungen + den Block `<!-- DOCS_SYNC_META ... -->` von unten UNVERAENDERT ans Ende des PR-Bodys kopieren (wichtig fuer die State-Verwaltung).
"""

ISSUE_INSTRUCTIONS_EN = """
## Task

Update the English documentation in this repository to match the GitLab commits listed above
(2vs2 soccer robot code, Bodensee Koalas).

Rules:
- Read the affected parts in the diffs and their context; the docs must describe the real code - do not invent anything.
- Keep the existing page structure, style, and MkDocs Material features; only add `mkdocs.yml` navigation entries when new pages are introduced.
- Keep content in sync with the German counterpart repository `JuKimpfler/2vs2-soccer-docs-de` (public) - mirror its structure and page layout.
- Only change docs content under `docs/` (and `mkdocs.yml` if needed).
- Do NOT touch: `.doc-sync/state.json`, `.github/`, `workflow/`.
- Create a draft pull request:
  - Branch: `copilot/docs-sync-<date>`
  - PR title starts with `[docs-sync] `
  - PR body: short summary of the doc changes + copy the `<!-- DOCS_SYNC_META ... -->` block from below to the END of the PR body UNCHANGED (required for state tracking).
"""


def http_json(url, token=None, method="GET", payload=None, params=None):
    if params:
        url = url + "?" + urllib.parse.urlencode(params)
    req = urllib.request.Request(url, method=method)
    req.add_header("Accept", "application/json")
    if token:
        req.add_header("Authorization", f"Bearer {token}")
        req.add_header("X-GitHub-Api-Version", "2022-11-28")
    data = None
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, data=data, timeout=60) as resp:
            body = resp.read().decode("utf-8")
            return json.loads(body) if body else None
    except urllib.error.HTTPError as err:
        detail = err.read().decode("utf-8", errors="replace")[:500]
        print(f"HTTP {err.code} on {method} {url}: {detail}", file=sys.stderr)
        raise


def load_state():
    if STATE_PATH.exists():
        return json.loads(STATE_PATH.read_text(encoding="utf-8"))
    return {"last_synced_at": {}, "last_synced_shas": {}, "last_attempt_at": None}


def save_state(state):
    STATE_PATH.parent.mkdir(parents=True, exist_ok=True)
    STATE_PATH.write_text(json.dumps(state, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def parse_ts(value):
    return datetime.fromisoformat(value.replace("Z", "+00:00"))


def gitlab_commits(project_path, ref, since_iso, token):
    url = f"{GITLAB_HOST}/api/v4/projects/{urllib.parse.quote(project_path, safe='')}/repository/commits"
    commits = http_json(url, token=token, params={"ref_name": ref, "since": since_iso, "per_page": 100})
    return commits or []


def gitlab_commit_diff(project_path, sha, token):
    url = f"{GITLAB_HOST}/api/v4/projects/{urllib.parse.quote(project_path, safe='')}/repository/commits/{sha}/diff"
    return http_json(url, token=token) or []


def truncate(text, limit):
    if len(text) <= limit:
        return text
    return text[:limit] + "\n... [Diff gekuerzt]"


def build_commit_section(project_key, commit, diff, token):
    lines = [f"### Commit `{commit['short_id']}` - {commit['title']}", f"Datum: {commit['committed_date']}", ""]
    used = 0
    for entry in diff:
        header = f"Datei: {entry.get('new_path') or entry.get('old_path')}"
        body = entry.get("diff", "")
        remaining = PER_COMMIT_DIFF_CHARS - used
        if remaining <= 0:
            lines.append(f"{header}: [Diff weggelassen, Limit erreicht]")
            continue
        piece = truncate(body, remaining)
        used += len(piece)
        lines.append(f"```diff\n--- {entry.get('old_path')}\n+++ {entry.get('new_path')}\n{piece}\n```")
    return "\n".join(lines)


def main():
    import os

    repo = os.environ["GITHUB_REPOSITORY"]
    gh_token = os.environ["GH_TOKEN"]
    gl_token = os.environ.get("GITLAB_TOKEN", "")
    language = os.environ.get("DOCS_LANGUAGE", "de")

    if not gl_token:
        print("FEHLER: Secret GITLAB_TOKEN ist nicht gesetzt. Bitte im Repo anlegen (GitLab PAT mit read_api).", file=sys.stderr)
        sys.exit(1)

    state = load_state()
    now = datetime.now(tz=timezone.utc)

    last_attempt = state.get("last_attempt_at")
    if last_attempt:
        elapsed = now - parse_ts(last_attempt)
        if elapsed < timedelta(hours=GATE_HOURS):
            print(f"Gate aktiv: letzter Lauf vor {elapsed}. Nichts zu tun (Intervall {GATE_HOURS} h).")
            return

    open_issues = http_json(f"{GITHUB_API}/repos/{repo}/issues", token=gh_token, params={"labels": LABEL, "state": "open", "per_page": 10})
    if open_issues:
        print(f"Es existiert noch ein offener docs-sync Issue (z. B. #{open_issues[0]['number']}). Erst den zugehoerigen PR mergen.")
        return

    lookback = now - timedelta(days=LOOKBACK_DAYS)
    per_project_new = {}
    meta = {}

    for key, cfg in GITLAB_PROJECTS.items():
        synced_at = state.get("last_synced_at", {}).get(key)
        synced_value = state.get("last_synced_shas", {}).get(key)
        synced_shas = {synced_value} if isinstance(synced_value, str) else set(synced_value or [])
        since_iso = synced_at or lookback.isoformat()
        commits = gitlab_commits(cfg["path"], cfg["ref"], since_iso, gl_token)
        new = [c for c in commits if c["id"] not in synced_shas]
        per_project_new[key] = new
        if new:
            newest = max(new, key=lambda c: c["committed_date"])
            meta[f"{key}_last_commit"] = newest["id"]
            meta[f"{key}_last_committed_at"] = newest["committed_date"]
        else:
            meta[f"{key}_last_commit"] = synced_value
            meta[f"{key}_last_committed_at"] = synced_at

    total_new = sum(len(v) for v in per_project_new.values())
    if total_new == 0:
        print("Keine neuen Commits in beiden GitLab-Projekten.")
        state["last_attempt_at"] = now.isoformat()
        save_state(state)
        commit_state("[docs-sync] state update (keine neuen Commits)")
        return

    print(f"{total_new} neue Commits gefunden, erstelle Issue ...")

    title = f"Docs-Sync {now.strftime('%Y-%m-%d')}: {total_new} neue GitLab-Commits"
    instructions = ISSUE_INSTRUCTIONS_DE if language == "de" else ISSUE_INSTRUCTIONS_EN

    meta_block = "<!-- DOCS_SYNC_META\n" + json.dumps(meta, ensure_ascii=False, indent=2) + "\n-->"
    header = (
        f"{instructions}\n\n"
        "---\n\n"
        "## GitLab-Aenderungen\n\n"
    )

    sections = []
    for key in ("teensy_code", "esp32_code"):
        new = per_project_new.get(key, [])
        if not new:
            continue
        cfg = GITLAB_PROJECTS[key]
        parts = [f"## Projekt `{key}`\nQuelle: {GITLAB_HOST}/{cfg['path']} (Branch `{cfg['ref']}`)\n"]
        for commit in sorted(new, key=lambda c: c["committed_date"]):
            diff = gitlab_commit_diff(cfg["path"], commit["id"], gl_token)
            parts.append(build_commit_section(key, commit, diff, gl_token))
        sections.append("\n\n".join(parts))

    chunks = [header]
    for section in sections:
        chunks[-1] += section + "\n\n"
        while len(chunks[-1]) > CHUNK_CHARS:
            cut = chunks[-1].rfind("\n\n### Commit", 0, CHUNK_CHARS)
            if cut <= len(header):
                cut = CHUNK_CHARS
            chunks.append(chunks[-1][cut:])
            chunks[-2] = chunks[-2][:cut]
            if len(chunks) > MAX_CHUNKS:
                break
        if len(chunks) > MAX_CHUNKS:
            break

    if len(chunks) > MAX_CHUNKS:
        chunks = chunks[:MAX_CHUNKS]
        chunks[-1] += "\n[Weitere Aenderungen gekuerzt - siehe Commit-Liste oben]\n"

    chunks[-1] = chunks[-1].rstrip() + "\n\n---\n\n" + meta_block + "\n"

    issue = http_json(f"{GITHUB_API}/repos/{repo}/issues", token=gh_token, method="POST", payload={"title": title, "body": chunks[0], "labels": [LABEL]})
    print(f"Issue #{issue['number']} erstellt: {issue['html_url']}")

    for chunk in chunks[1:]:
        http_json(f"{GITHUB_API}/repos/{repo}/issues/{issue['number']}/comments", token=gh_token, method="POST", payload={"body": chunk})

    assign_token = os.environ.get("COPILOT_ASSIGN_TOKEN", "") or gh_token
    assign_payload = {
        "assignees": ["copilot-swe-agent[bot]"],
        "agent_assignment": {"target_repo": repo, "base_branch": DOCS_BRANCH, "custom_instructions": "", "custom_agent": "", "model": ""},
    }
    try:
        result = http_json(f"{GITHUB_API}/repos/{repo}/issues/{issue['number']}/assignees", token=assign_token, method="POST", payload=assign_payload)
        assigned = [a.get("login", "") for a in (result or {}).get("assignees", [])]
        if any("copilot" in login.lower() for login in assigned):
            print(f"Copilot zugewiesen: {assigned}")
        else:
            raise RuntimeError(f"Zuweisung bestätigt nicht den Copilot-Bot (assignees={assigned})")
    except (urllib.error.HTTPError, RuntimeError) as err:
        print(f"WARNUNG: Copilot konnte nicht automatisch zugewiesen werden ({err}). Bitte den Issue manuell Copilot zuweisen.", file=sys.stderr)
        http_json(f"{GITHUB_API}/repos/{repo}/issues/{issue['number']}/comments", token=gh_token, method="POST", payload={"body": "⚠️ Copilot konnte nicht automatisch zugewiesen werden. Bitte diesen Issue manuell dem Assignee „Copilot“ zuweisen, damit der Agent startet."})

    state["last_attempt_at"] = now.isoformat()
    save_state(state)
    commit_state(f"[docs-sync] prepare run {now.strftime('%Y-%m-%d %H:%M')} UTC")


def commit_state(message):
    subprocess.run(["git", "config", "user.name", "github-actions[bot]"], check=True)
    subprocess.run(["git", "config", "user.email", "github-actions[bot]@users.noreply.github.com"], check=True)
    subprocess.run(["git", "add", str(STATE_PATH)], check=True)
    diff = subprocess.run(["git", "status", "--porcelain", "--", str(STATE_PATH)], capture_output=True, text=True, check=True).stdout.strip()
    if not diff:
        print("State unverändert - kein Commit nötig.")
        return
    subprocess.run(["git", "commit", "-m", message], check=True)
    subprocess.run(["git", "push", "origin", "HEAD"], check=True)


if __name__ == "__main__":
    main()
