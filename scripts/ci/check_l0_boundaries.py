#!/usr/bin/env python3
"""Check L0 dependency boundaries, shared version drift, and CI/CODEOWNERS hygiene."""

import argparse
import re
import sys
from collections import defaultdict
from pathlib import Path

L0_HARD_REPOS = [
    "core",
    "wheelos_msgs",
    "common",
    "transform",
    "hardware",
    "safety",
]
L0_OPTIONAL_REPOS = ["map"]
PLATFORM_TOOL_REPOS = ["simulation", "tool_kit"]
CHECKED_REPOS = L0_HARD_REPOS + L0_OPTIONAL_REPOS + PLATFORM_TOOL_REPOS
L1_L2_MODULES = {
    "wheelos_camera_perception",
    "wheelos_control",
    "wheelos_hmi",
    "wheelos_lidar_perception",
    "wheelos_localization",
    "wheelos_mission",
    "wheelos_multimodal_perception",
    "wheelos_perception",
    "wheelos_planning",
    "wheelos_prediction",
    "wheelos_routing",
    "wheelos_world_model",
}
TRACKED_DEPS = {
    "abseil-cpp",
    "boost.filesystem",
    "eigen",
    "protobuf",
    "rules_cc",
    "rules_python",
    "wheelos_common",
    "wheelos_core",
    "yaml-cpp",
}
DEP_RE = re.compile(r'bazel_dep\(\s*name\s*=\s*"([^"]+)"\s*,\s*version\s*=\s*"([^"]+)"')


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--strict", action="store_true", help="Exit 1 on L0->L1/L2 reverse deps.")
    parser.add_argument("--require-repos", action="store_true", help="Exit 1 if any checked repo is missing.")
    args = parser.parse_args()

    pkgs = args.root / "pkgs"
    reverse_deps = []
    missing_repos = []
    versions = defaultdict(lambda: defaultdict(list))
    missing_ci = []
    missing_owners = []

    for repo in CHECKED_REPOS:
        repo_dir = pkgs / repo
        if not repo_dir.is_dir():
            missing_repos.append(repo)
            continue
        mod_file = repo_dir / "MODULE.bazel"
        if mod_file.is_file():
            for name, ver in DEP_RE.findall(mod_file.read_text()):
                if name in L1_L2_MODULES:
                    reverse_deps.append((repo, name, ver))
                if name in TRACKED_DEPS:
                    versions[name][ver].append(repo)
        wf_dir = repo_dir / ".github" / "workflows"
        if not wf_dir.is_dir() or not any(wf_dir.glob("*.y*ml")):
            missing_ci.append(repo)
        if not (repo_dir / ".github" / "CODEOWNERS").is_file():
            missing_owners.append(repo)

    print("=== L0 -> L1/L2 reverse dependencies ===")
    if reverse_deps:
        for repo, dep, ver in reverse_deps:
            print(f"  [VIOLATION] {repo} -> {dep}@{ver}")
    else:
        print("  (none)")

    print("=== Shared dependency version drift across L0 ===")
    for dep in sorted(versions):
        if len(versions[dep]) > 1:
            detail = ", ".join(f"{v} ({'/'.join(rs)})" for v, rs in sorted(versions[dep].items()))
            print(f"  [DRIFT] {dep}: {detail}")

    print("=== L0 governance gaps ===")
    print(f"  Missing repos:        {', '.join(missing_repos) or '(none)'}")
    print(f"  Missing CI workflows: {', '.join(missing_ci) or '(none)'}")
    print(f"  Missing CODEOWNERS:   {', '.join(missing_owners) or '(none)'}")

    if args.require_repos and missing_repos:
        return 1
    return 1 if (args.strict and reverse_deps) else 0


if __name__ == "__main__":
    sys.exit(main())
