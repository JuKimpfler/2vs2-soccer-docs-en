#!/usr/bin/env python3
"""Spiegelt die GitLab-Projekte (ref master) nach code/ und legt Download-Archive unter docs/downloads/ ab."""

import os
import shutil
import sys
import tarfile
import tempfile
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

GITLAB_HOST = "https://git.markdorf-robotics.de"
GITLAB_API = f"{GITLAB_HOST}/api/v4"
GITLAB_PROJECTS = {"teensy_code": 446, "esp32_code": 447}
GITLAB_REF = "master"
CODE_ROOT = Path("code")
DOWNLOAD_DIR = Path("docs/downloads")
ARCHIVE_NAMES = {"teensy_code": "teensy-code-master.zip", "esp32_code": "esp32-code-master.zip"}


def download_archive(project_id, token):
    query = urllib.parse.urlencode({"sha": GITLAB_REF})
    request = urllib.request.Request(
        f"{GITLAB_API}/projects/{project_id}/repository/archive.tar.gz?{query}",
        headers={"PRIVATE-TOKEN": token},
    )
    with urllib.request.urlopen(request, timeout=300) as response:
        return response.read()


def main():
    token = os.environ.get("GITLAB_TOKEN", "")
    if not token:
        print("FEHLER: GITLAB_TOKEN fehlt.", file=sys.stderr)
        sys.exit(1)

    DOWNLOAD_DIR.mkdir(parents=True, exist_ok=True)

    for project_path, project_id in GITLAB_PROJECTS.items():
        try:
            archive_bytes = download_archive(project_id, token)
        except urllib.error.HTTPError as error:
            print(f"FEHLER: Archiv von {project_path} nicht abrufbar (HTTP {error.code}).", file=sys.stderr)
            sys.exit(1)

        target = CODE_ROOT / project_path
        with tempfile.TemporaryDirectory() as tmp:
            tar_path = Path(tmp) / "archive.tar.gz"
            tar_path.write_bytes(archive_bytes)
            extract_root = Path(tmp) / "extract"
            extract_root.mkdir()
            with tarfile.open(tar_path) as tar:
                tar.extractall(extract_root, filter="data")

            top_dirs = [entry for entry in extract_root.iterdir()]
            if len(top_dirs) != 1 or not top_dirs[0].is_dir():
                print(f"FEHLER: Unerwartetes Archiv-Layout fuer {project_path}.", file=sys.stderr)
                sys.exit(1)

            if target.exists():
                shutil.rmtree(target)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(top_dirs[0]), str(target))

        zip_path = DOWNLOAD_DIR / ARCHIVE_NAMES[project_path]
        shutil.make_archive(str(zip_path.with_suffix("")), "zip", str(target))
        file_count = sum(1 for entry in target.rglob("*") if entry.is_file())
        print(f"GESPIEGELT: {target} ({file_count} Dateien, Archiv {zip_path.name})")

    print("Mirror abgeschlossen.")


if __name__ == "__main__":
    main()
