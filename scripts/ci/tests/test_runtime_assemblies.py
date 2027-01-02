"""Build the source and archive forms of the no-device runtime assemblies."""

import os
import subprocess
import tarfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def build(*arguments):
    return subprocess.run(
        [
            "python3",
            "scripts/bzlmod.py",
            "dev",
            "build",
            "--config=cpu",
            "--config=opt",
            "--jobs=4",
            "--noshow_progress",
            *arguments,
        ],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )


class RuntimeAssemblyTest(unittest.TestCase):
    def test_build_and_archive_share_setup_entrypoint(self):
        labels = [
            f"//tools/{module}:{target}"
            for module in ("system", "transform")
            for target in ("runtime", "runtime_tar")
        ]
        result = build(*labels)
        self.assertEqual(result.returncode, 0, result.stderr[-10000:])
        for module in ("system", "transform"):
            with self.subTest(module=module):
                root = ROOT / "bazel-bin/tools" / module / "runtime"
                result = subprocess.run(
                    [
                        "bash",
                        "-c",
                        'source "$1/bin/setup.bash"; '
                        'printf "%s" "$WHEELOS_RUNTIME_ROOT"',
                        "bash",
                        str(root),
                    ],
                    cwd=ROOT,
                    env=dict(os.environ),
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(Path(result.stdout), root.resolve())
                archive = ROOT / "bazel-bin/tools" / module / "runtime_tar.tar.gz"
                with tarfile.open(archive, "r:gz") as package:
                    members = set(package.getnames())
                    self.assertIn("bin/setup.bash", members)
                    if module == "transform":
                        self.assertIn("lib/libstatic_transform_component.so", members)

    def test_vehicle_requires_explicit_configuration(self):
        result = build(
            "--nobuild",
            "--//tools/system:vehicle=true",
            "//tools/system:runtime",
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("required runtime input is empty", result.stderr)
        self.assertIn("//tools/system:configuration_required", result.stderr)

    def test_explicit_vehicle_inputs_allow_analysis(self):
        # These labels are analysis fixtures, not a valid vehicle configuration.
        result = build(
            "--nobuild",
            "--//tools/system:vehicle=true",
            "--//tools/system:vehicle_config="
            "//products/minimal_sim:conf/global_flagfile.txt",
            "--//tools/system:vehicle_parameters="
            "//configs/platforms/default:vehicle_param",
            "--//tools/system:vehicle_flags="
            "//products/minimal_sim:conf/global_flagfile.txt",
            "//tools/system:runtime",
        )
        self.assertEqual(result.returncode, 0, result.stderr[-10000:])


if __name__ == "__main__":
    unittest.main()
