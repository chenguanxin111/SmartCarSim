#!/usr/bin/env python3
"""Cross-platform SHA-256 integrity tool for SmartCarSim core platform files."""

import argparse
import hashlib
import json
from pathlib import Path
import sys


def collect_platform_files(repo_root: Path):
    rel_files = []
    for top in ("CMakeLists.txt", "sim_config.json"):
        p = repo_root / top
        if p.is_file():
            rel_files.append(top)

    for subdir, ext in (("include", ".h"), ("src", ".cpp")):
        d = repo_root / subdir
        if d.is_dir():
            for p in d.rglob(f"*{ext}"):
                if p.is_file():
                    rel_files.append(p.relative_to(repo_root).as_posix())

    return sorted(set(rel_files))


def sha256_normalized(path: Path) -> str:
    raw = path.read_bytes().replace(b"\r\n", b"\n")
    return hashlib.sha256(raw).hexdigest()


def compute_hashes(repo_root: Path):
    files_map = {}
    canonical_lines = []
    for rel in collect_platform_files(repo_root):
        h = sha256_normalized(repo_root / rel)
        files_map[rel] = h
        canonical_lines.append(f"{rel}:{h}\n")
    root_hash = hashlib.sha256("".join(canonical_lines).encode("utf-8")).hexdigest()
    return files_map, root_hash


def main():
    parser = argparse.ArgumentParser(description="Verify or generate SmartCarSim platform integrity manifest.")
    parser.add_argument("--generate", action="store_true", help="Regenerate platform_manifest.json")
    parser.add_argument("--root", default=str(Path(__file__).resolve().parent.parent),
                        help="SmartCarSim repository root")
    args = parser.parse_args()

    repo_root = Path(args.root).resolve()
    manifest_path = repo_root / "platform_manifest.json"

    files_map, root_hash = compute_hashes(repo_root)

    if args.generate:
        manifest = {
            "version": 1,
            "root_sha256": root_hash,
            "files": files_map,
        }
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        print(f"[Platform] Generated {manifest_path} ({len(files_map)} files, root={root_hash[:8]}...)")
        return 0

    if not manifest_path.is_file():
        print(f"[Platform] UNCHECKED: {manifest_path} not found.", file=sys.stderr)
        return 2

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    exp_root = manifest.get("root_sha256", "")
    exp_files = manifest.get("files", {})

    diffs = []
    for rel, actual_h in files_map.items():
        if rel not in exp_files:
            diffs.append(f"  + extra: {rel}")
        elif exp_files[rel] != actual_h:
            diffs.append(f"  * modified: {rel}")
    for rel in exp_files:
        if rel not in files_map:
            diffs.append(f"  - missing: {rel}")

    if not diffs and root_hash == exp_root:
        print(f"[Platform] VERIFIED (sha256={root_hash[:8]}, files={len(files_map)})")
        return 0

    print(f"[Platform] MODIFIED (expected={exp_root[:8]}, actual={root_hash[:8]})")
    for line in diffs:
        print(line)
    return 1


if __name__ == "__main__":
    sys.exit(main())
