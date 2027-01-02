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
    "hardware/build",
    "hardware/hal",
    "hardware/canbus",
    "hardware/gnss",
    "hardware/vehicle",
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
    "gflags",
    "googletest",
    "protobuf",
    "rules_cc",
    "rules_python",
    "wheelos_common",
    "wheelos_core",
    "wheelos_msgs",
    "yaml-cpp",
}
DEP_RE = re.compile(r'bazel_dep\(\s*name\s*=\s*"([^"]+)"\s*,\s*version\s*=\s*"([^"]+)"')
OVERRIDE_RE = re.compile(r"common:dev\s+--override_module=([^=]+)=")
FORBIDDEN_SOURCE_OVERRIDE_RE = re.compile(
    r"(?m)^\s*(local_path|git|archive)_override\s*\("
)
PRODUCT_REF_RE = re.compile(r"//products/([^/:]+)")
APOLLO_PATH_RE = re.compile(r"/apollo/")
DOMAIN_PREFIXES = ("wheelos_", "hardware.")
LEGACY_APOLLO_PATH_ALLOWLIST: set[str] = set()
TOOL_KIT_TRANSITIVE_OVERRIDES: set[str] = set()


MINIMAL_SIM_DEPS = {"wheelos_control", "wheelos_localization"}


def check_root(root: Path) -> tuple[list[str], list[str]]:
    errors = []
    warnings = []
    module_text = (root / "MODULE.bazel").read_text(encoding="utf-8")
    dev_rc_text = (root / ".bazelrc.dev").read_text(encoding="utf-8")

    if FORBIDDEN_SOURCE_OVERRIDE_RE.search(module_text):
        errors.append(
            "MODULE.bazel must not contain source overrides (use --config=dev)."
        )

    declared = {
        name
        for name, _ in DEP_RE.findall(module_text)
        if name.startswith(DOMAIN_PREFIXES)
    }
    direct_l1_l2 = sorted((declared & L1_L2_MODULES) - MINIMAL_SIM_DEPS)
    if direct_l1_l2:
        errors.append(
            "MODULE.bazel must not declare L1/L2 algorithm modules: "
            f"{', '.join(direct_l1_l2)}"
        )
    overridden = set(OVERRIDE_RE.findall(dev_rc_text))
    missing_overrides = sorted(declared - overridden)
    if missing_overrides:
        errors.append(
            f".bazelrc.dev missing overrides for: {', '.join(missing_overrides)}"
        )
    extra_overrides = sorted(overridden - declared)
    unexpected_overrides = sorted(set(extra_overrides) - TOOL_KIT_TRANSITIVE_OVERRIDES)
    if unexpected_overrides:
        errors.append(
            ".bazelrc.dev has undeclared overrides outside tool_kit transitives: "
            f"{', '.join(unexpected_overrides)}"
        )
    transitive_overrides = sorted(set(extra_overrides) & TOOL_KIT_TRANSITIVE_OVERRIDES)
    if transitive_overrides:
        warnings.append(
            "Temporary tool_kit transitive overrides "
            "(remove once upstream splits tool_kit): "
            f"{', '.join(transitive_overrides)}"
        )

    products_dir = root / "products"
    if products_dir.is_dir():
        for build_file in sorted(products_dir.glob("*/BUILD")):
            own_product = build_file.parent.name
            for ref in sorted(
                set(PRODUCT_REF_RE.findall(build_file.read_text(encoding="utf-8")))
            ):
                if ref != own_product:
                    errors.append(
                        f"Cross-product coupling: {build_file.relative_to(root)} "
                        f"references //products/{ref}"
                    )

    if (root / "modules").exists():
        errors.append(
            "Integration root must not contain modules/; "
            "move tools to wheelos_tool_kit or their owning module repo."
        )

    for top in ("products", "configs"):
        base = root / top
        if not base.is_dir():
            continue
        for path in sorted(base.rglob("*")):
            if (
                not path.is_file()
                or "__pycache__" in path.parts
                or path.suffix in {".py", ".pyc", ".md", ".bzl"}
                or path.name == "BUILD"
            ):
                continue
            rel = path.relative_to(root).as_posix()
            if APOLLO_PATH_RE.search(path.read_text(encoding="utf-8")):
                if rel in LEGACY_APOLLO_PATH_ALLOWLIST:
                    warnings.append(f"Legacy /apollo/ path (pending cleanup): {rel}")
                else:
                    errors.append(f"Hardcoded /apollo/ path in {rel}")

    return errors, warnings


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root", type=Path, default=Path(__file__).resolve().parents[2]
    )
    parser.add_argument(
        "--strict", action="store_true", help="Exit 1 on L0->L1/L2 reverse deps."
    )
    parser.add_argument(
        "--require-repos",
        action="store_true",
        help="Exit 1 if any checked repo is missing.",
    )
    args = parser.parse_args()

    root_errors, root_warnings = check_root(args.root)
    print("=== Root boundary & hygiene checks ===")
    for err in root_errors:
        print(f"  [ERROR] {err}")
    for warn in root_warnings:
        print(f"  [WARN] {warn}")
    if not root_errors and not root_warnings:
        print("  (ok)")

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
        if "/" not in repo:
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
            detail = ", ".join(
                f"{v} ({'/'.join(rs)})" for v, rs in sorted(versions[dep].items())
            )
            print(f"  [DRIFT] {dep}: {detail}")

    print("=== L0 governance gaps ===")
    print(f"  Missing repos:        {', '.join(missing_repos) or '(none)'}")
    print(f"  Missing CI workflows: {', '.join(missing_ci) or '(none)'}")
    print(f"  Missing CODEOWNERS:   {', '.join(missing_owners) or '(none)'}")

    if root_errors:
        return 1
    if args.require_repos and missing_repos:
        return 1
    return 1 if (args.strict and reverse_deps) else 0


if __name__ == "__main__":
    sys.exit(main())
