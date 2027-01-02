"""TDD unit tests for the WheelOS startup preflight gate."""

import hashlib
import importlib.util
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location(
    "preflight", ROOT / "scripts/preflight.py"
)
preflight = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(preflight)


def _create_valid_runtime(root: Path) -> None:
    for rel in (
        "bin/setup.bash",
        "bin/mainboard",
        "bin/cyber_launch",
        "bin/cyber_recorder",
        "bin/cyber_monitor",
        "conf/cyber.pb.conf",
    ):
        p = root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(
            "#!/bin/sh\n" if rel.startswith("bin/") else "ok\n", encoding="utf-8"
        )
        if rel.startswith("bin/"):
            p.chmod(0o755)
    (root / "conf/simulation").mkdir(parents=True, exist_ok=True)
    (root / "conf/simulation/simulation.conf").write_text(
        "--sim_receive_guardian=true\n", encoding="utf-8"
    )
    (root / "conf/guardian").mkdir(parents=True, exist_ok=True)
    (root / "conf/guardian/guardian_conf.pb.txt").write_text(
        "require_initial_system_status: true\nestop_latch_enable: true\n",
        encoding="utf-8",
    )
    (root / "launch").mkdir(parents=True, exist_ok=True)
    (root / "launch/app.launch").write_text(
        "<cyber><module><name>m</name><dag_conf>dag/m.dag</dag_conf>"
        "<process_name>m</process_name></module></cyber>\n",
        encoding="utf-8",
    )
    (root / "dag").mkdir(parents=True, exist_ok=True)
    (root / "dag/m.dag").write_text(
        'module_config { module_library: "libm.so" }\n', encoding="utf-8"
    )


class PreflightTest(unittest.TestCase):
    def test_valid_runtime_passes(self):
        with tempfile.TemporaryDirectory() as tmp:
            rt = Path(tmp)
            _create_valid_runtime(rt)
            report = preflight.run_checks(rt)
            self.assertEqual(report["status"], "ok", report)
            self.assertEqual(report["summary"]["fail"], 0)

    def test_missing_core_entry_and_duplicate_cyber_conf_fail(self):
        with tempfile.TemporaryDirectory() as tmp:
            rt = Path(tmp)
            _create_valid_runtime(rt)
            (rt / "bin/cyber_monitor").unlink()
            (rt / "conf/nested").mkdir(parents=True)
            (rt / "conf/nested/cyber.pb.conf").write_text("dup\n", encoding="utf-8")
            report = preflight.run_checks(rt)
            self.assertEqual(report["status"], "fail")
            names = {c["name"] for c in report["checks"] if c["status"] == "FAIL"}
            self.assertIn("core.entries", names)
            self.assertIn("conf.single_cyber_conf", names)

    def test_embedded_data_artifact_and_unsafe_paths_fail(self):
        with tempfile.TemporaryDirectory() as tmp:
            rt = Path(tmp)
            _create_valid_runtime(rt)
            (rt / "assets").mkdir()
            (rt / "assets/model.engine").write_bytes(b"bin")
            (rt / "dag/m.dag").write_text(
                'module_config { module_library: "/apollo/lib/libm.so" '
                'config_file_path: "../secret.conf" }\n',
                encoding="utf-8",
            )
            report = preflight.run_checks(rt)
            names = {c["name"] for c in report["checks"] if c["status"] == "FAIL"}
            self.assertIn("runtime.no_embedded_artifacts", names)
            self.assertIn("dag.safe_paths", names)

    def test_unsafe_defaults_fail(self):
        with tempfile.TemporaryDirectory() as tmp:
            rt = Path(tmp)
            _create_valid_runtime(rt)
            (rt / "conf/simulation/simulation.conf").write_text(
                "--sim_receive_guardian=false\n", encoding="utf-8"
            )
            (rt / "conf/guardian/guardian_conf.pb.txt").write_text(
                "require_initial_system_status: false\nestop_latch_enable: false\n",
                encoding="utf-8",
            )
            (rt / "conf/vehicle").mkdir(parents=True)
            (rt / "conf/vehicle/canbus_conf.pb.txt").write_text(
                "driving_mode: COMPLETE_AUTO_DRIVE\n" "driving_mode: COMPLETE_MANUAL\n",
                encoding="utf-8",
            )
            report = preflight.run_checks(rt)
            names = {c["name"] for c in report["checks"] if c["status"] == "FAIL"}
            self.assertIn("safety.simulation_guardian", names)
            self.assertIn("safety.guardian_defaults", names)
            self.assertIn("safety.vehicle_manual_default", names)

    def test_comments_and_conflicting_sim_guardian_values_are_not_false_passes(self):
        with tempfile.TemporaryDirectory() as tmp:
            rt = Path(tmp)
            _create_valid_runtime(rt)
            (rt / "conf/simulation/simulation.conf").write_text(
                "--sim_receive_guardian=true\n" "--sim_receive_guardian=false\n",
                encoding="utf-8",
            )
            (rt / "conf/guardian/guardian_conf.pb.txt").write_text(
                "require_initial_system_status: true\n"
                "require_initial_system_status: false\n",
                encoding="utf-8",
            )
            report = preflight.run_checks(rt)
            names = {c["name"] for c in report["checks"] if c["status"] == "FAIL"}
            self.assertIn("safety.simulation_guardian", names)
            self.assertIn("safety.guardian_defaults", names)

    def test_checksum_verification_passes_and_detects_tampering(self):
        with tempfile.TemporaryDirectory() as tmp:
            rt = Path(tmp)
            _create_valid_runtime(rt)
            asset = Path(tmp) / "extrinsics.yaml"
            asset.write_text("yaw: 0.0\n", encoding="utf-8")
            digest = hashlib.sha256(asset.read_bytes()).hexdigest()
            manifest = Path(tmp) / "SHA256SUMS"
            manifest.write_text(f"{digest}  {asset}\n", encoding="utf-8")

            ok_report = preflight.run_checks(rt, checksums_file=manifest)
            self.assertEqual(ok_report["status"], "ok", ok_report)

            asset.write_text("yaw: 1.5\n", encoding="utf-8")
            bad_report = preflight.run_checks(rt, checksums_file=manifest)
            self.assertEqual(bad_report["status"], "fail")
            names = {c["name"] for c in bad_report["checks"] if c["status"] == "FAIL"}
            self.assertIn("assets.checksums", names)

    def test_cli_json_output_and_exit_code(self):
        with tempfile.TemporaryDirectory() as tmp:
            rt = Path(tmp)
            _create_valid_runtime(rt)
            rc = preflight.main(["--runtime", str(rt), "--json"])
            self.assertEqual(rc, 0)
            (rt / "bin/mainboard").unlink()
            rc_fail = preflight.main(["--runtime", str(rt), "--json"])
            self.assertEqual(rc_fail, 1)


if __name__ == "__main__":
    unittest.main()
