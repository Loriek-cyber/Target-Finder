#!/usr/bin/env python3
"""Sync local tesi_latex/ directory to an Overleaf project via session cookie.

Environment variables:
  OVERLEAF_SESSION     Value of the `overleaf_session2` browser cookie (required)
  OVERLEAF_PROJECT_ID  Target Overleaf project ID (default: 6b240e7a9cf88478241d1600)
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path
from typing import Dict, Set

import pyoverleaf

DEFAULT_PROJECT_ID = "6b240e7a9cf88478241d1600"
DEFAULT_SOURCE_DIR = Path(__file__).resolve().parent.parent / "tesi_latex"

EXCLUDE_DIRS = {".git", "__pycache__"}
EXCLUDE_FILES = {
    "Makefile",
    ".gitignore",
    ".gitkeep",
    "main.pdf",
    "tesi_overleaf.zip",
}
EXCLUDE_SUFFIXES = (
    ".aux",
    ".log",
    ".toc",
    ".lof",
    ".lot",
    ".out",
    ".bbl",
    ".blg",
    ".fdb_latexmk",
    ".fls",
    ".synctex.gz",
    ".xmpdata",
    ".xmpi",
)


def collect_local_files(source_dir: Path) -> Dict[str, Path]:
    """Return mapping of relative POSIX paths -> absolute Path for files to sync."""
    files: Dict[str, Path] = {}
    for root, dirs, filenames in os.walk(source_dir):
        dirs[:] = [d for d in dirs if d not in EXCLUDE_DIRS]
        for fname in filenames:
            if fname in EXCLUDE_FILES or fname.endswith(EXCLUDE_SUFFIXES):
                continue
            full_path = Path(root) / fname
            rel_path = full_path.relative_to(source_dir).as_posix()
            files[rel_path] = full_path
    return dict(sorted(files.items()))


def index_remote_tree(
    folder: pyoverleaf.ProjectFolder,
    prefix: str = "",
) -> tuple[Dict[str, pyoverleaf.ProjectFolder], Dict[str, pyoverleaf.ProjectFile]]:
    """Build dicts of relative path -> ProjectFolder and relative path -> ProjectFile."""
    folders: Dict[str, pyoverleaf.ProjectFolder] = {prefix: folder}
    files: Dict[str, pyoverleaf.ProjectFile] = {}
    for child in folder.children:
        rel = f"{prefix}/{child.name}" if prefix else child.name
        if isinstance(child, pyoverleaf.ProjectFolder):
            sub_folders, sub_files = index_remote_tree(child, rel)
            folders.update(sub_folders)
            files.update(sub_files)
        else:
            files[rel] = child
    return folders, files


def ensure_remote_folder(
    api: pyoverleaf.Api,
    project_id: str,
    rel_dir: str,
    remote_folders: Dict[str, pyoverleaf.ProjectFolder],
) -> pyoverleaf.ProjectFolder:
    """Recursively ensure a remote folder exists and return it."""
    if rel_dir in remote_folders:
        return remote_folders[rel_dir]
    parent_dir = "/".join(rel_dir.split("/")[:-1])
    folder_name = rel_dir.split("/")[-1]
    parent_folder = ensure_remote_folder(api, project_id, parent_dir, remote_folders)
    print(f"[mkdir]  {rel_dir}")
    created = api.project_create_folder(project_id, parent_folder.id, folder_name)
    remote_folders[rel_dir] = created
    return created


def sync(source_dir: Path, project_id: str, session_cookie: str, delete_stale: bool = True) -> None:
    if not source_dir.is_dir():
        raise FileNotFoundError(f"Source directory not found: {source_dir}")

    api = pyoverleaf.Api()
    api.login_from_cookies({"overleaf_session2": session_cookie})

    try:
        root_folder = api.project_get_files(project_id)
    except Exception as exc:
        print(
            "ERROR: Unable to access Overleaf project. "
            "Check that OVERLEAF_SESSION (overleaf_session2 cookie) is valid and not expired.",
            file=sys.stderr,
        )
        raise exc

    remote_folders, remote_files = index_remote_tree(root_folder)
    local_files = collect_local_files(source_dir)

    needed_dirs: Set[str] = {""}
    for rel_path in local_files:
        parts = rel_path.split("/")[:-1]
        for i in range(1, len(parts) + 1):
            needed_dirs.add("/".join(parts[:i]))

    for rel_path, full_path in local_files.items():
        parent_dir = "/".join(rel_path.split("/")[:-1])
        file_name = rel_path.split("/")[-1]
        target_folder = ensure_remote_folder(api, project_id, parent_dir, remote_folders)
        content = full_path.read_bytes()
        print(f"[upload] {rel_path} ({len(content)} bytes)")
        api.project_upload_file(project_id, target_folder.id, file_name, content)

    if delete_stale:
        stale_files = sorted(set(remote_files.keys()) - set(local_files.keys()))
        for rel_path in stale_files:
            print(f"[delete] {rel_path}")
            api.project_delete_entity(project_id, remote_files[rel_path])

        stale_dirs = sorted(
            (set(remote_folders.keys()) - needed_dirs),
            key=lambda p: p.count("/"),
            reverse=True,
        )
        for rel_dir in stale_dirs:
            if not rel_dir:
                continue
            print(f"[rmdir]  {rel_dir}")
            api.project_delete_entity(project_id, remote_folders[rel_dir])

    print(
        f"Sync completed: {len(local_files)} files synced to "
        f"https://www.overleaf.com/project/{project_id}"
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Sync tesi_latex/ to Overleaf")
    parser.add_argument(
        "--source",
        type=Path,
        default=DEFAULT_SOURCE_DIR,
        help="Local LaTeX directory to sync (default: tesi_latex/)",
    )
    parser.add_argument(
        "--project-id",
        default=os.environ.get("OVERLEAF_PROJECT_ID", DEFAULT_PROJECT_ID),
        help="Overleaf project ID",
    )
    parser.add_argument(
        "--no-delete",
        action="store_true",
        help="Do not delete files on Overleaf that are missing locally",
    )
    args = parser.parse_args()

    session_cookie = os.environ.get("OVERLEAF_SESSION", "").strip()
    if not session_cookie:
        print(
            "ERROR: OVERLEAF_SESSION environment variable is not set.\n"
            "Set it to the value of your `overleaf_session2` browser cookie.",
            file=sys.stderr,
        )
        return 1

    # Allow passing either the raw cookie value or "overleaf_session2=<value>"
    if session_cookie.startswith("overleaf_session2="):
        session_cookie = session_cookie.split("=", 1)[1]

    sync(
        source_dir=args.source,
        project_id=args.project_id,
        session_cookie=session_cookie,
        delete_stale=not args.no_delete,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
