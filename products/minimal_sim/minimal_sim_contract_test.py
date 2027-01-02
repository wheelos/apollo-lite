"""Contract checks for the assembled minimal_sim Core runtime product."""

import os
import re
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


def _find_runtime_root() -> Path:
    candidates = [
        Path("products/minimal_sim/minimal_sim"),
        Path(__file__).resolve().parent / "minimal_sim",
    ]
    for candidate in candidates:
        if candidate.is_dir():
            return candidate.resolve()
    raise FileNotFoundError(f"minimal_sim runtime root not found in {candidates}")


class MinimalSimContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = _find_runtime_root()

    def test_core_tools_and_single_cyber_conf(self):
        for rel in (
            "bin/setup.bash",
            "bin/mainboard",
            "bin/cyber_launch",
            "bin/cyber_recorder",
            "bin/cyber_monitor",
            "conf/cyber.pb.conf",
        ):
            path = self.root / rel
            self.assertTrue(path.exists(), f"missing runtime entry: {rel}")

        cyber_confs = list((self.root / "conf").rglob("cyber.pb.conf"))
        self.assertEqual(
            [p.relative_to(self.root).as_posix() for p in cyber_confs],
            ["conf/cyber.pb.conf"],
        )

    def test_launch_dags_libraries_and_process_isolation(self):
        launch_path = self.root / "launch/minimal_sim/minimal_sim.launch"
        tree = ET.parse(launch_path)
        modules = tree.getroot().findall("module")
        self.assertEqual(len(modules), 7)
        names = {mod.findtext("name") for mod in modules}
        self.assertEqual(
            names,
            {
                "static_transform",
                "rtk_localization",
                "collision_guardian",
                "monitor",
                "guardian",
                "control",
                "simulation",
            },
        )

        seen_processes = set()
        for mod in modules:
            name = mod.findtext("name")
            dag_rel = mod.findtext("dag_conf")
            proc = mod.findtext("process_name")
            self.assertTrue(name and dag_rel and proc)
            self.assertNotIn(proc, seen_processes, f"shared process_name: {proc}")
            seen_processes.add(proc)
            self.assertFalse(dag_rel.startswith("/"), f"absolute dag path: {dag_rel}")
            self.assertNotIn("..", dag_rel.split("/"), f"traversal in dag: {dag_rel}")

            dag_path = self.root / dag_rel
            self.assertTrue(dag_path.is_file(), f"missing dag: {dag_rel}")
            text = dag_path.read_text()
            self.assertNotIn("lib/components/", text, f"stale lib path in {dag_rel}")

            for lib in re.findall(r'module_library\s*:\s*"([^"]+)"', text):
                self.assertFalse(lib.startswith("/"), f"absolute lib: {lib}")
                self.assertNotIn("/apollo/", lib, f"hardcoded /apollo lib: {lib}")
                lib_path = (
                    (self.root / "lib" / lib) if "/" not in lib else (self.root / lib)
                )
                self.assertTrue(lib_path.exists(), f"missing lib {lib} for {dag_rel}")

            for field in ("config_file_path", "flag_file_path"):
                for val in re.findall(rf'{field}\s*:\s*"([^"]+)"', text):
                    self.assertFalse(val.startswith("/"), f"absolute {field}: {val}")
                    self.assertNotIn(
                        "/apollo/", val, f"hardcoded /apollo {field}: {val}"
                    )
                    self.assertNotIn(
                        "..", val.split("/"), f"traversal in {field}: {val}"
                    )
                    self.assertTrue(
                        (self.root / val).is_file(), f"missing {val} for {dag_rel}"
                    )

    def test_optional_launch_smoke(self):
        if os.environ.get("RUN_MINIMAL_SIM_SMOKE") != "1":
            self.skipTest("set RUN_MINIMAL_SIM_SMOKE=1 to run Cyber launch smoke")

        command = (
            'source "$1/bin/setup.bash"; '
            "cyber_launch start launch/minimal_sim/minimal_sim.launch >/dev/null 2>&1; "
            "sleep 3; "
            "cyber_diag --topology --json; "
            "status=$?; "
            "cyber_launch stop launch/minimal_sim/minimal_sim.launch >/dev/null 2>&1; "
            "exit $status"
        )
        result = subprocess.run(
            ["bash", "-c", command, "smoke", str(self.root)],
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_closed_loop_safety_overrides_and_no_embedded_artifacts(self):
        sim_conf = (self.root / "conf/simulation/simulation.conf").read_text()
        self.assertIn("--sim_receive_guardian=true", sim_conf)

        mon_conf = (self.root / "conf/monitor/monitor.conf").read_text()
        self.assertIn("--monitor_allow_headless_mode=true", mon_conf)
        self.assertIn("--monitor_enable_safety_in_sim=true", mon_conf)

        guard_conf = (self.root / "conf/guardian/guardian_conf.pb.txt").read_text()
        self.assertIn("require_initial_system_status: true", guard_conf)
        self.assertIn("estop_latch_enable: true", guard_conf)

        global_flags = (self.root / "conf/global_flagfile.txt").read_text()
        self.assertIn("--use_sim_time=true", global_flags)
        self.assertIn("--use_cyber_time=true", global_flags)
        self.assertNotIn("/apollo/", global_flags)

        self.assertTrue(
            (self.root / "conf/vehicles/default/vehicle_param.pb.txt").is_file(),
            "missing default vehicle_param.pb.txt",
        )
        self.assertTrue(
            (self.root / "conf/vehicles/default/vehicle_model_config.pb.txt").is_file(),
            "missing default vehicle_model_config.pb.txt",
        )

        forbidden_suffixes = (".record", ".onnx", ".engine", ".trt", ".log")
        for path in self.root.rglob("*"):
            if path.is_file():
                self.assertFalse(
                    path.name.endswith(forbidden_suffixes),
                    (
                        "unexpected artifact bundled in runtime: "
                        f"{path.relative_to(self.root)}"
                    ),
                )

    def test_relocated_setup_bash(self):
        with tempfile.TemporaryDirectory(prefix="minimal-sim-reloc-") as tmp:
            relocated = Path(tmp) / "relocated runtime"
            shutil.copytree(self.root, relocated, symlinks=True)

            result = subprocess.run(
                [
                    "bash",
                    "-c",
                    (
                        'source "$1/bin/setup.bash" && '
                        'printf "%s\\n%s\\n" '
                        '"$WHEELOS_RUNTIME_ROOT" "$LD_LIBRARY_PATH"'
                    ),
                    "test",
                    str(relocated),
                ],
                env={
                    "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
                    "LD_LIBRARY_PATH": "",
                },
                capture_output=True,
                text=True,
                check=True,
            )
            lines = result.stdout.splitlines()
            self.assertEqual(lines[0], str(relocated))
            self.assertTrue(lines[1].startswith(str(relocated / "lib")))
            self.assertNotIn(".cache/bazel", result.stdout)


if __name__ == "__main__":
    unittest.main()
