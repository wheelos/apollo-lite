#!/usr/bin/env python3
"""Automated preflight gate for an assembled WheelOS runtime directory."""

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

PASS = "PASS"
FAIL = "FAIL"

REQUIRED_ENTRIES = (
    "bin/setup.bash",
    "bin/mainboard",
    "bin/cyber_launch",
    "bin/cyber_recorder",
    "bin/cyber_monitor",
    "conf/cyber.pb.conf",
)
FORBIDDEN_SUFFIXES = (".record", ".onnx", ".engine", ".trt", ".log")
PATH_FIELD_RE = re.compile(
    r'(?:module_library|config_file_path|flag_file_path)\s*:\s*"([^"]+)"'
)


def _check(name: str, ok: bool, detail: str, hint: str = "") -> dict[str, Any]:
    return {
        "name": name,
        "status": PASS if ok else FAIL,
        "detail": detail,
        "hint": "" if ok else hint,
    }


def _text_has_true_assignment(text: str, key: str) -> bool:
    stripped = "\n".join(
        line.split("#", 1)[0].strip()
        for line in text.splitlines()
        if line.strip() and not line.strip().startswith("#")
    )
    matches = list(
        re.finditer(
            rf"(?:^|\n){re.escape(key)}\s*:\s*(true|false)\s*$",
            stripped,
            re.MULTILINE,
        )
    )
    return len(matches) == 1 and matches[0].group(1).lower() == "true"


def _text_has_true_flag(text: str, flag: str) -> bool:
    stripped = "\n".join(
        line.split("#", 1)[0].strip()
        for line in text.splitlines()
        if line.strip() and not line.strip().startswith("#")
    )
    matches = list(
        re.finditer(
            rf"(?:^|\n){re.escape(flag)}\s*=\s*(true|false)\s*$",
            stripped,
            re.MULTILINE,
        )
    )
    return len(matches) == 1 and matches[0].group(1).lower() == "true"


def _text_has_enum(text: str, key: str, value: str) -> bool:
    stripped = "\n".join(
        line.split("#", 1)[0].strip()
        for line in text.splitlines()
        if line.strip() and not line.strip().startswith("#")
    )
    matches = list(
        re.finditer(
            rf"(?:^|\n){re.escape(key)}\s*:\s*([A-Za-z0-9_]+)\s*$",
            stripped,
            re.MULTILINE,
        )
    )
    return len(matches) == 1 and matches[0].group(1) == value


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _check_checksums(checksums_file: Path) -> dict[str, Any]:
    if not checksums_file.is_file():
        return _check(
            "assets.checksums",
            False,
            f"checksum file not found: {checksums_file}",
            "provide a valid SHA256SUMS manifest",
        )
    mismatches = []
    checked = 0
    for lineno, raw in enumerate(
        checksums_file.read_text(encoding="utf-8").splitlines(), 1
    ):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split(maxsplit=1)
        if len(parts) != 2:
            mismatches.append(f"line {lineno}: invalid format")
            continue
        expected, target_str = parts[0].lower(), parts[1].lstrip("*").strip()
        target = Path(target_str)
        if not target.is_absolute():
            target = checksums_file.parent / target
        if not target.is_file():
            mismatches.append(f"missing: {target_str}")
            continue
        checked += 1
        actual = _sha256(target)
        if actual != expected:
            mismatches.append(f"mismatch: {target_str}")
    if mismatches:
        return _check(
            "assets.checksums",
            False,
            "; ".join(mismatches[:5]),
            "re-verify external calibration/map/model artifacts before launch",
        )
    return _check("assets.checksums", True, f"{checked} asset(s) verified")


def run_checks(
    runtime: Path,
    checksums_file: Path | None = None,
    live: bool = False,
) -> dict[str, Any]:
    checks: list[dict[str, Any]] = []
    root = runtime.resolve()

    missing = [rel for rel in REQUIRED_ENTRIES if not (root / rel).exists()]
    checks.append(
        _check(
            "core.entries",
            not missing,
            f"missing: {', '.join(missing)}" if missing else "all core entries present",
            "rebuild the runtime product or re-extract the release tarball",
        )
    )

    conf_dir = root / "conf"
    cyber_confs = (
        sorted(p.relative_to(root).as_posix() for p in conf_dir.rglob("cyber.pb.conf"))
        if conf_dir.is_dir()
        else []
    )
    checks.append(
        _check(
            "conf.single_cyber_conf",
            cyber_confs == ["conf/cyber.pb.conf"],
            f"found: {cyber_confs}",
            "runtime must contain exactly one conf/cyber.pb.conf",
        )
    )

    embedded = [
        p.relative_to(root).as_posix()
        for p in root.rglob("*")
        if p.is_file() and p.name.endswith(FORBIDDEN_SUFFIXES)
    ]
    checks.append(
        _check(
            "runtime.no_embedded_artifacts",
            not embedded,
            (
                f"found: {', '.join(sorted(embedded)[:5])}"
                if embedded
                else "no embedded data/log/model artifacts"
            ),
            "keep recordings, logs, and large models/engines outside the runtime tree",
        )
    )

    bad_dag_paths = []
    dag_dir = root / "dag"
    if dag_dir.is_dir():
        for dag_file in sorted(dag_dir.rglob("*.dag")):
            text = dag_file.read_text(encoding="utf-8", errors="replace")
            for val in PATH_FIELD_RE.findall(text):
                if val.startswith("/") or "/apollo/" in val or ".." in val.split("/"):
                    bad_dag_paths.append(f"{dag_file.relative_to(root)}:{val}")
    checks.append(
        _check(
            "dag.safe_paths",
            not bad_dag_paths,
            (
                f"unsafe paths: {', '.join(bad_dag_paths[:5])}"
                if bad_dag_paths
                else "all DAG paths are runtime-relative"
            ),
            "use runtime-relative paths in DAG files",
        )
    )

    bad_launch_paths = []
    launch_dir = root / "launch"
    launch_text_parts: list[str] = []
    if launch_dir.is_dir():
        for launch_file in sorted(launch_dir.rglob("*.launch")):
            launch_text = launch_file.read_text(encoding="utf-8", errors="replace")
            launch_text_parts.append(launch_text)
            try:
                tree = ET.parse(launch_file)
            except ET.ParseError as exc:
                bad_launch_paths.append(f"{launch_file.relative_to(root)}:{exc}")
                continue
            for mod in tree.getroot().findall("module"):
                dag_conf = mod.findtext("dag_conf") or ""
                if (
                    dag_conf.startswith("/")
                    or "/apollo/" in dag_conf
                    or ".." in dag_conf.split("/")
                ):
                    bad_launch_paths.append(
                        f"{launch_file.relative_to(root)}:{dag_conf}"
                    )
    checks.append(
        _check(
            "launch.safe_paths",
            not bad_launch_paths,
            (
                f"unsafe launch entries: {', '.join(bad_launch_paths[:5])}"
                if bad_launch_paths
                else "all launch DAG paths are runtime-relative"
            ),
            "use runtime-relative dag_conf values in launch XML",
        )
    )

    sim_conf = root / "conf/simulation/simulation.conf"
    if sim_conf.is_file():
        sim_text = sim_conf.read_text(encoding="utf-8")
        checks.append(
            _check(
                "safety.simulation_guardian",
                _text_has_true_flag(sim_text, "--sim_receive_guardian"),
                (
                    "guardian reception enabled"
                    if _text_has_true_flag(sim_text, "--sim_receive_guardian")
                    else "--sim_receive_guardian=true not set"
                ),
                "enable --sim_receive_guardian=true in conf/simulation/simulation.conf",
            )
        )

    launch_text = "\n".join(launch_text_parts).lower()
    if "simulation" in launch_text or "guardian" in launch_text:
        required_sim = root / "conf/simulation/simulation.conf"
        required_guard = root / "conf/guardian/guardian_conf.pb.txt"
        checks.append(
            _check(
                "safety.required_closed_loop_configs",
                required_sim.is_file() and required_guard.is_file(),
                (
                    "simulation and guardian configs present"
                    if required_sim.is_file() and required_guard.is_file()
                    else "missing simulation or guardian config required by launch"
                ),
                "package conf/simulation/simulation.conf and "
                "conf/guardian/guardian_conf.pb.txt",
            )
        )

    guard_conf = root / "conf/guardian/guardian_conf.pb.txt"
    if guard_conf.is_file():
        guard_text = guard_conf.read_text(encoding="utf-8")
        ok_guard = _text_has_true_assignment(
            guard_text, "require_initial_system_status"
        ) and _text_has_true_assignment(guard_text, "estop_latch_enable")
        checks.append(
            _check(
                "safety.guardian_defaults",
                ok_guard,
                (
                    "guardian safe defaults enabled"
                    if ok_guard
                    else "guardian safe defaults disabled"
                ),
                "set require_initial_system_status: true and estop_latch_enable: true",
            )
        )

    for canbus_conf in (
        sorted(conf_dir.rglob("canbus_conf.pb.txt")) if conf_dir.is_dir() else []
    ):
        canbus_text = canbus_conf.read_text(encoding="utf-8")
        checks.append(
            _check(
                "safety.vehicle_manual_default",
                _text_has_enum(canbus_text, "driving_mode", "COMPLETE_MANUAL"),
                (
                    f"{canbus_conf.relative_to(root)} defaults to COMPLETE_MANUAL"
                    if _text_has_enum(canbus_text, "driving_mode", "COMPLETE_MANUAL")
                    else (
                        f"{canbus_conf.relative_to(root)} "
                        "missing COMPLETE_MANUAL default"
                    )
                ),
                "vehicle configuration must default to COMPLETE_MANUAL",
            )
        )

    if checksums_file is not None:
        checks.append(_check_checksums(checksums_file))

    if live:
        proc = subprocess.run(
            [
                "bash",
                "-c",
                'source "$1/bin/setup.bash" && cyber_diag --topology --json',
                "preflight",
                str(root),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        checks.append(
            _check(
                "live.cyber_diag",
                proc.returncode == 0,
                (
                    "cyber_diag passed"
                    if proc.returncode == 0
                    else (proc.stderr or proc.stdout).strip()[:200]
                ),
                "inspect cyber_diag output before starting vehicle/sensor modules",
            )
        )

    passed = sum(1 for c in checks if c["status"] == PASS)
    failed = len(checks) - passed
    return {
        "runtime": str(root),
        "status": "ok" if failed == 0 else "fail",
        "summary": {"pass": passed, "fail": failed},
        "checks": checks,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Validate a WheelOS runtime directory before startup."
    )
    parser.add_argument(
        "--runtime",
        type=Path,
        default=None,
        help="Runtime root path (defaults to $WHEELOS_RUNTIME_ROOT).",
    )
    parser.add_argument(
        "--checksums",
        type=Path,
        default=None,
        help="Optional SHA256SUMS manifest for external calibration/map/model files.",
    )
    parser.add_argument(
        "--live",
        action="store_true",
        help="Also run 'cyber_diag --topology --json' inside the sourced runtime.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Emit machine-readable JSON output.",
    )
    args = parser.parse_args(argv)

    runtime = args.runtime
    if runtime is None:
        env_root = os.environ.get("WHEELOS_RUNTIME_ROOT")
        if not env_root:
            parser.error("pass --runtime or source bin/setup.bash first")
        runtime = Path(env_root)

    report = run_checks(runtime, checksums_file=args.checksums, live=args.live)
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        for c in report["checks"]:
            line = f"[{c['status']}] {c['name']}: {c['detail']}"
            if c["hint"]:
                line += f" (hint: {c['hint']})"
            print(line)
        print(
            f"Summary: {report['summary']['pass']} passed, "
            f"{report['summary']['fail']} failed"
        )
    return 0 if report["status"] == "ok" else 1


if __name__ == "__main__":
    sys.exit(main())
