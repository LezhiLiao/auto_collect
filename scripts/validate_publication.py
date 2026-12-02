#!/usr/bin/env python3
"""Offline publication integrity check; never import archived hardware modules."""
from pathlib import Path
import hashlib
import json
import re
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]


def check():
    failures = []
    files = sorted(set(subprocess.check_output(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard"],
        cwd=ROOT, text=True).splitlines()))
    for name in files:
        path = ROOT / name
        if not path.is_file():
            failures.append(f"Missing file: {name}")
            continue
        try:
            if path.suffix == ".json":
                json.loads(path.read_text())
            elif path.suffix in (".yaml", ".yml"):
                yaml.safe_load(path.read_text())
            elif path.suffix == ".md":
                body = re.sub(r"(?ms)^[ \t]*\x60{3}.*?^[ \t]*\x60{3}[ \t]*$", "", path.read_text())
                for target in re.findall(r"!?\[[^\]]*\]\(([^)\n]+)\)", body):
                    target = target.strip("<>").split("#", 1)[0]
                    if not target or re.match(r"[a-zA-Z]+:", target) or target.startswith("/"):
                        continue
                    if not (path.parent / target).exists():
                        failures.append(f"Broken link: {name}: {target}")
        except (ValueError, yaml.YAMLError) as exc:
            failures.append(f"Parse error: {name}: {exc}")
    manifests = [
        ("release_manifest.json", None, "path", "sha256"),
        ("v2/source_manifest.json", "entries", "published_path", "published_sha256"),
        ("v2/full_process_test/source_manifest.json", "entries", "published_path", "sha256"),
    ]
    for name, items_key, path_key, hash_key in manifests:
        data = json.loads((ROOT / name).read_text())
        entries = data[items_key] if items_key else data
        for row in entries:
            path = ROOT / row[path_key]
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != row[hash_key]:
                failures.append(f"Hash mismatch: {name}: {row[path_key]}")
        if name == "release_manifest.json":
            expected = set(files) - {name}
            actual = {row[path_key] for row in entries}
            if expected != actual:
                failures.append(f"Release file inventory mismatch: missing={sorted(expected-actual)}, extra={sorted(actual-expected)}")
    summary = json.loads((ROOT / "v2/full_process_test/collection_summary.json").read_text())
    for phase in ("objects", "background"):
        p = summary["phases"][phase]
        if p["state_rows"] != p["views"] or p["total_pngs"] != p["views"] * 4:
            failures.append(f"Inconsistent completed counts: {phase}")
        for camera in p["cameras"].values():
            if camera["frames"] != p["views"] or camera["color_pngs"] != p["views"] or camera["depth_pngs"] != p["views"]:
                failures.append(f"Inconsistent camera counts: {phase}")
    if sum(p["total_pngs"] for p in summary["phases"].values()) != summary["total_pngs"]:
        failures.append("Inconsistent total PNG count")
    registration = json.loads((ROOT / "v2/full_process_test/registration_summary.json").read_text())
    if registration["new_handeye_solved"] or not registration["existing_handeye_verified_locally"]:
        failures.append("Completed calibration provenance changed")
    if failures:
        print("\n".join(failures))
        return 1
    print(f"Publication validation passed: {len(files)} files; links, JSON/YAML, manifests, collection accounting.")
    return 0


if __name__ == "__main__":
    sys.exit(check())
