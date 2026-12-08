#!/usr/bin/env python3
"""Generiert die Aenderungshistorie (GitGraph.js-JSON + Changelog-Tabelle) aus der
GitLab-Commit-History der Roboter-Projekte.

Das Tool ist die alleinige Quelle fuer `docs/diagrams/historie-<project>.json` und die
Tabelle in `docs/aenderungen.md` - nicht von Hand schreiben, sondern neu generieren.
Die JSON-Dateien werden von `overrides/javascripts/git-history.js` mit GitGraph.js
als zwei getrennte Commit-Graphen (Teensy / ESP32) gerendert, mit Autor pro Farbe
und Text.

    # Im CI (mit GITLAB_TOKEN) - holt selbst von GitLab:
    python3 generate_history_graph.py --write

    # Offline - Commits aus JSON-Datei im Format:
    # {"teensy_code": [{"short_id": "...", "title": "...", "author_name": "...",
    #                   "committed_date": "..."}], "esp32_code": [...]}
    python3 generate_history_graph.py --input commits.json --write

Ausgabe (bei --write): aktualisiert docs/diagrams/historie-teensy_code.json und
docs/diagrams/historie-esp32_code.json und druckt die Tabellenzeilen fuer
docs/aenderungen.md nach stdout.
"""

import argparse
import json
import os
import re
import sys
import urllib.parse
import urllib.request
from datetime import datetime, timedelta, timezone

GITLAB_HOST = os.environ.get("GITLAB_HOST", "https://git.markdorf-robotics.de")
PROJECTS = {
    "teensy_code": "koalas/2vs2_soccer/teensy_code",
    "esp32_code": "koalas/2vs2_soccer/esp32_code",
}
PROJECT_LABELS = {"teensy_code": "Teensy", "esp32_code": "ESP32"}
MAX_COMMITS = int(os.environ.get("HISTORY_MAX_COMMITS", "40"))  # je Projekt
TABLE_ROWS = int(os.environ.get("HISTORY_TABLE_ROWS", "15"))
SUBJECT_MAX = 60
UNKNOWN_AUTHOR = "unbekannt"

# Bekannte kryptische Commit-Titel -> klare Kurzbeschreibung (Deutsch).
# Alles, was hier nicht drinsteht, wird 1:1 aus dem Commit-Titel uebernommen.
TITLE_MAP = {
    "sim": "Sim-Tools aktualisiert",
    "radar addr": "Radar-Adressen angepasst",
    "display": "Display-Implementierung",
    "schuss": "Schuss-Funktion im MainProgramm",
    "doc": "Doku aktualisiert",
    "debugging": "Debugging Lowlevel-Kommunikation",
    "testing": "Tests nach Lowlevel-Migration",
    "checking": "Code-Review-Anpassungen",
    "pds checkup": "PDS-Konfiguration ueberprueft",
    "motorne": "Motor-Zuordnung angepasst (motorne)",
    "button invert": "Button-Logik invertiert",
    "main": "main.c ueberarbeitet",
    "setup": "Setup aktualisiert",
    "test modus aktiviert zum testen": "Testmodus aktiviert",
    "energy meassurement": "Energiemessung ergaenzt",
    "teensy zu teensy sync": "Teensy-zu-Teensy-Sync",
}


def normalize_commit(c):
    """Akzeptiert GitLab-REST- und GraphQL-Feldnamen."""
    author = (c.get("author_name") or c.get("authorName") or "").strip()
    return {
        "short_id": c.get("short_id") or c.get("shortId") or (c.get("id") or c.get("sha") or "")[:8],
        "title": (c.get("title") or "").strip(),
        "author": author or UNKNOWN_AUTHOR,
        "committed_date": c.get("committed_date") or c.get("committedDate") or c.get("created_at") or "",
        "parents": list(c.get("parent_ids") or c.get("parentIds") or c.get("parents") or []),
    }


def clean_label(title):
    """Commit-Titel -> klares, kurzes Label."""
    t = " ".join(title.split())
    key = t.lower().rstrip(".")
    t = TITLE_MAP.get(key, t)
    t = t.replace('"', "'").replace(";", ",")
    # Merge-Commits klar benennen: "Merge branch 'X' into 'Y'" -> "Merge: X -> Y"
    m = re.match(r"Merge (?:branch|remote-tracking branch) '([^']+)'(?: into '([^']+)')?", t, re.I)
    if m:
        src = m.group(1)
        dst = m.group(2) or "master"
        if src in ("master", "origin/master"):
            t = f"Merge: {dst} synchronisiert"
        else:
            t = f"Merge: {src} -> {dst}"
    if len(t) > SUBJECT_MAX:
        t = t[: SUBJECT_MAX - 1].rstrip() + "…"
    return t


def fetch_commits(project_path, token, days=365):
    """Holt Commits (neueste zuerst) direkt von GitLab."""
    since = (datetime.now(tz=timezone.utc) - timedelta(days=days)).isoformat()
    url = f"{GITLAB_HOST}/api/v4/projects/{urllib.parse.quote(project_path, safe='')}/repository/commits"
    req = urllib.request.Request(url + "?" + urllib.parse.urlencode(
        {"ref_name": "master", "since": since, "per_page": 100}))
    req.add_header("PRIVATE-TOKEN", token)
    with urllib.request.urlopen(req, timeout=30) as resp:
        return json.load(resp)


def _merge_source_branch(commit):
    """Quell-Branch eines Merge-Commits aus dem Label, sonst synthetischer Name.

    "Merge: X synchronisiert" (master in einen Zweig uebernommen) liefert
    "master" - d. h. kein eigener Zweig, wird als normaler Commit gerendert.
    """
    t = clean_label(commit["title"])
    m = re.match(r"Merge: (.+) synchronisiert$", t)
    if m:
        return "master"
    m = re.match(r"Merge: (.+) -> (.+)$", t)
    if m:
        src = m.group(1).strip()
        if src not in ("master", "origin/master"):
            return src
    return f"branch-{commit['short_id'][:4]}"


def assign_topology(items):
    """Rekonstruiert Branches/Merges aus den Parent-Beziehungen.

    items: chronologisch (aelteste zuerst). Setzt je Commit 'branch',
    'fork_from' (nur beim ersten Commit eines Zweigs) und 'merge_from'
    (nur bei Merge-Commits). Lines laufen ueber First-Parents, Seiten-Zweige
    werden rekursiv ueber die zweiten Eltern abgestiegen.
    """
    for c in items:
        c["branch"] = "master"
        c["fork_from"] = None
        c["merge_from"] = None
    if not items:
        return
    by_sha = {c["short_id"]: c for c in items}
    assigned = set()
    fork_base = {}

    def walk_chain(sha, branch, fork_from):
        # Erst die komplette First-Parent-Kette zuordnen, dann die
        # Seitenzweige der gesammelten Merges (aelteste zuerst) rekursiv
        # absteigen - endet am Fork-Punkt, der dem uebergeordneten Zweig
        # gehoert und damit schon zugeordnet ist.
        if branch not in fork_base:
            fork_base[branch] = fork_from
        merges = []
        while sha and sha in by_sha and sha not in assigned:
            c = by_sha[sha]
            assigned.add(sha)
            c["branch"] = branch
            if len(c["parents"]) >= 2:
                merges.append(c)
            sha = c["parents"][0] if c["parents"] else None
        for c in reversed(merges):
            sub = _merge_source_branch(c)
            if sub not in ("master", branch):
                c["merge_from"] = sub
                walk_chain(c["parents"][1], sub, branch)

    # First-Parent-Kette vom Head absteigen (= master im Fenster)
    head = items[-1]
    walk_chain(head["short_id"], "master", None)

    # Rest (z. B. Zweige, deren Merge ausserhalb des Fensters liegt)
    for c in items:
        if c["short_id"] not in assigned:
            if len(c["parents"]) >= 2:
                src = _merge_source_branch(c)
                c["merge_from"] = src if src != "master" else None
                walk_chain(c["short_id"], src, "master")
            else:
                walk_chain(c["short_id"], "master", None)

    # fork_from auf den chronologisch ersten Commit jedes Zweigs setzen
    for c in items:
        c["fork_from"] = None
    earliest = {}
    for c in items:
        b = c["branch"]
        if b != "master" and (b not in earliest or c["committed_date"] < earliest[b]["committed_date"]):
            earliest[b] = c
    for b, c in earliest.items():
        c["fork_from"] = fork_base.get(b) or "master"


def order_for_render(items):
    """Stellt sicher, dass Commits eines Zweigs vor seinem Merge-Commit stehen."""
    ops = list(items)
    for _ in range(10):
        moved = False
        pos = {c["short_id"]: i for i, c in enumerate(ops)}
        for merge in ops:
            src = merge.get("merge_from")
            if not src:
                continue
            late = [c for c in ops if c["branch"] == src and pos[c["short_id"]] > pos[merge["short_id"]]]
            if not late:
                continue
            merge_pos = pos[merge["short_id"]]
            moving = [c for c in ops if c["branch"] == src and pos[c["short_id"]] > merge_pos]
            for c in moving:
                ops.remove(c)
            insert_at = pos[merge["short_id"]] - len(moving)
            for offset, c in enumerate(moving):
                ops.insert(insert_at + offset, c)
            moved = True
            break
        if not moved:
            break
    return ops


def generate(commits_by_project):
    """Erzeugt ({dateiname: json_text}, table_markdown) aus {projekt: [commits neueste zuerst]}."""
    files = {}
    flat = []
    for project, commits in commits_by_project.items():
        items = sorted(
            (normalize_commit(c) for c in commits),
            key=lambda c: c["committed_date"],
            reverse=True,  # neueste zuerst
        )
        older_until = ""
        if len(items) > MAX_COMMITS:
            older_until = items[MAX_COMMITS]["committed_date"][:10] or items[MAX_COMMITS - 1]["committed_date"][:10]
            items = items[:MAX_COMMITS]
        items.reverse()  # chronologisch (aelteste zuerst) fuer GitGraph.js
        assign_topology(items)
        items = order_for_render(items)

        data = {
            "project": project,
            "label": PROJECT_LABELS.get(project, project),
            "repo_url": f"{GITLAB_HOST}/{PROJECTS[project]}/-/commits/master",
            "commits": [
                {
                    "hash": c["short_id"],
                    "subject": clean_label(c["title"]),
                    "author": c["author"],
                    "date": c["committed_date"][:10],
                    "branch": c["branch"],
                    "fork_from": c["fork_from"],
                    "merge_from": c["merge_from"],
                }
                for c in items
            ],
        }
        if older_until:
            data["older_until"] = older_until
        name = f"historie-{project}.json"
        files[name] = json.dumps(data, ensure_ascii=False, indent=2) + "\n"

        for c in items:
            flat.append((project, c))

    # Tabelle (neueste zuerst, projektuebergreifend)
    flat.sort(key=lambda pc: pc[1]["committed_date"], reverse=True)
    rows = []
    for project, c in flat[:TABLE_ROWS]:
        date = c["committed_date"][:10]
        desc = clean_label(c["title"]).replace("|", "\\|")
        author = c["author"].replace("|", "\\|")
        rows.append(f"| {date} | {PROJECT_LABELS.get(project, project)} | `{c['short_id']}` | {author} | {desc} |")
    return files, "\n".join(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--input", help="JSON-Datei {projekt: [commits]} statt GitLab-API")
    ap.add_argument("--write", action="store_true",
                    help="docs/diagrams/historie-<project>.json aktualisieren")
    ap.add_argument("--table-only", action="store_true", help="nur Tabellenzeilen ausgeben")
    args = ap.parse_args()

    if args.input:
        with open(args.input, encoding="utf-8") as f:
            data = json.load(f)
    else:
        token = os.environ.get("GITLAB_TOKEN", "")
        if not token:
            sys.exit("FEHLER: GITLAB_TOKEN fehlt (oder --input verwenden).")
        data = {key: fetch_commits(path, token) for key, path in PROJECTS.items()}

    files, table = generate(data)
    if args.table_only:
        print(table)
        return
    if args.write:
        for name, content in sorted(files.items()):
            out = os.path.join("docs", "diagrams", name)
            with open(out, "w", encoding="utf-8") as f:
                f.write(content)
            print(f"{out} aktualisiert.", file=sys.stderr)
        print("Tabellenzeilen fuer docs/aenderungen.md:", file=sys.stderr)
    print("<!--TABLE-->")
    print(table)
    for name, content in sorted(files.items()):
        print(f"<!--{name}-->")
        print(content)


if __name__ == "__main__":
    main()
