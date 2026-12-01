#!/usr/bin/env python3
"""Spiegelt den docs/-Ordner der GitLab-Projekte (ref master) nach docs/gitlab/ in diesem Repo."""

import json
import os
import sys
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

GITLAB_HOST = "https://git.markdorf-robotics.de"
GITLAB_API = f"{GITLAB_HOST}/api/v4"
GITLAB_PROJECTS = {"teensy_code": 446, "esp32_code": 447}
GITLAB_REF = "master"
SOURCE_DIR = "docs"
MIRROR_ROOT = Path("docs/gitlab")


def gitlab_request(path, token, binary=False):
    request = urllib.request.Request(f"{GITLAB_API}{path}", headers={"PRIVATE-TOKEN": token})
    with urllib.request.urlopen(request, timeout=60) as response:
        data = response.read()
        headers = {key.lower(): value for key, value in response.headers.items()}
    if binary:
        return data, headers
    return json.loads(data.decode("utf-8")), headers


def list_tree(project_id, token):
    entries = []
    page = 1
    while True:
        query = urllib.parse.urlencode({
            "path": SOURCE_DIR,
            "ref": GITLAB_REF,
            "recursive": "true",
            "per_page": 100,
            "page": page,
        })
        data, headers = gitlab_request(f"/projects/{project_id}/repository/tree?{query}", token)
        entries.extend(data)
        next_page = headers.get("x-next-page", "")
        if not next_page:
            break
        page = int(next_page)
    return entries


def download_file(project_id, file_path, token):
    encoded = urllib.parse.quote(file_path, safe="")
    query = urllib.parse.urlencode({"ref": GITLAB_REF})
    data, _ = gitlab_request(f"/projects/{project_id}/repository/files/{encoded}/raw?{query}", token, binary=True)
    return data


def main():
    token = os.environ.get("GITLAB_TOKEN", "")
    if not token:
        print("FEHLER: GITLAB_TOKEN fehlt.", file=sys.stderr)
        sys.exit(1)

    total_written = 0
    total_deleted = 0
    for project_path, project_id in GITLAB_PROJECTS.items():
        target_dir = MIRROR_ROOT / project_path
        try:
            entries = list_tree(project_id, token)
        except urllib.error.HTTPError as error:
            if error.code == 404:
                print(f"INFO: Kein {SOURCE_DIR}/-Ordner in {project_path} - uebersprungen.")
                continue
            print(f"FEHLER: Tree von {project_path} nicht abrufbar (HTTP {error.code}).", file=sys.stderr)
            sys.exit(1)

        blobs = [entry for entry in entries if entry.get("type") == "blob"]
        expected = set()
        for blob in blobs:
            relative = blob["path"][len(SOURCE_DIR) + 1:]
            expected.add(relative)
            target = target_dir / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            content = download_file(project_id, blob["path"], token)
            if target.exists() and target.read_bytes() == content:
                continue
            target.write_bytes(content)
            print(f"AKTUALISIERT: {target}")
            total_written += 1

        if target_dir.exists():
            for existing in sorted(target_dir.rglob("*")):
                if not existing.is_file():
                    continue
                relative = existing.relative_to(target_dir).as_posix()
                if relative not in expected:
                    existing.unlink()
                    print(f"GELOESCHT: {existing}")
                    total_deleted += 1

    if total_written == 0 and total_deleted == 0:
        print("Mirror ist aktuell - keine Aenderungen.")
        return
    print(f"Mirror aktualisiert: {total_written} geaendert, {total_deleted} geloescht.")


if __name__ == "__main__":
    main()
