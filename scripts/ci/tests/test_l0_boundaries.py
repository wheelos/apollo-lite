"""TDD contract tests for WheelOS integration-root boundary checks."""

import importlib.util
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    "check_l0_boundaries", ROOT / "scripts/ci/check_l0_boundaries.py"
)
boundaries = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(boundaries)


def _write_minimal_root(root: Path) -> None:
    (root / "MODULE.bazel").write_text(
        'module(name = "apollo")\n'
        'bazel_dep(name = "wheelos_core", version = "1.0.6", repo_name = "core")\n'
        'bazel_dep(name = "wheelos_msgs", version = "0.1.6")\n'
        'bazel_dep(name = "wheelos_control", version = "0.1.0")\n'
        'bazel_dep(name = "wheelos_localization", version = "0.1.0")\n',
        encoding="utf-8",
    )
    (root / ".bazelrc.dev").write_text(
        "common:dev --override_module=wheelos_core=%workspace%/pkgs/core\n"
        "common:dev --override_module=wheelos_msgs=%workspace%/pkgs/wheelos_msgs\n"
        "common:dev --override_module=wheelos_control=%workspace%/pkgs/control\n"
        "common:dev --override_module="
        "wheelos_localization=%workspace%/pkgs/localization\n",
        encoding="utf-8",
    )


class BoundaryContractTest(unittest.TestCase):
    def test_clean_minimal_root_passes_without_errors_or_warnings(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _write_minimal_root(root)
            errors, warnings = boundaries.check_root(root)
            self.assertEqual(errors, [])
            self.assertEqual(warnings, [])

    def test_rejects_modules_directory_in_integration_root(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _write_minimal_root(root)
            (root / "modules/tools/demo").mkdir(parents=True)
            errors, _ = boundaries.check_root(root)
            self.assertTrue(
                any("must not contain modules/" in err for err in errors), errors
            )

    def test_rejects_direct_l1_l2_bazel_dep_and_unexpected_override(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _write_minimal_root(root)
            (root / "MODULE.bazel").write_text(
                (root / "MODULE.bazel").read_text(encoding="utf-8")
                + 'bazel_dep(name = "wheelos_planning", version = "0.1.0")\n',
                encoding="utf-8",
            )
            (root / ".bazelrc.dev").write_text(
                (root / ".bazelrc.dev").read_text(encoding="utf-8")
                + "common:dev --override_module="
                "wheelos_planning=%workspace%/pkgs/planning\n"
                + "common:dev --override_module=wheelos_extra=%workspace%/pkgs/extra\n",
                encoding="utf-8",
            )
            errors, _ = boundaries.check_root(root)
            self.assertTrue(any("wheelos_planning" in err for err in errors), errors)
            self.assertTrue(any("wheelos_extra" in err for err in errors), errors)

    def test_rejects_cross_product_coupling_and_apollo_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _write_minimal_root(root)
            (root / "products/alpha/conf").mkdir(parents=True)
            (root / "products/alpha/BUILD").write_text(
                'x = "//products/beta:foo"\n', encoding="utf-8"
            )
            (root / "products/alpha/conf/app.conf").write_text(
                "--log_dir=/apollo/data/log\n", encoding="utf-8"
            )
            errors, _ = boundaries.check_root(root)
            self.assertTrue(
                any("Cross-product coupling" in err for err in errors), errors
            )
            self.assertTrue(
                any("Hardcoded /apollo/ path" in err for err in errors), errors
            )

    def test_rejects_unknown_tool_kit_override_after_decoupling(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _write_minimal_root(root)
            (root / ".bazelrc.dev").write_text(
                (root / ".bazelrc.dev").read_text(encoding="utf-8")
                + "common:dev --override_module="
                "wheelos_prediction=%workspace%/pkgs/prediction\n",
                encoding="utf-8",
            )
            errors, _ = boundaries.check_root(root)
            self.assertTrue(
                any("wheelos_prediction" in error for error in errors), errors
            )

    def test_real_repository_passes_root_boundary_contract(self):
        errors, _ = boundaries.check_root(ROOT)
        self.assertEqual(errors, [])

    def test_toolkit_has_no_direct_l1_l2_dependencies(self):
        module_file = ROOT / "pkgs/tool_kit/MODULE.bazel"
        text = module_file.read_text(encoding="utf-8")
        l1_l2_names = [
            "wheelos_camera_perception",
            "wheelos_hmi",
            "wheelos_lidar_perception",
            "wheelos_localization",
            "wheelos_perception",
            "wheelos_planning",
            "wheelos_prediction",
            "wheelos_routing",
            "wheelos_world_model",
        ]
        for name in l1_l2_names:
            self.assertNotIn(f'bazel_dep(name = "{name}"', text)

    def test_tracked_bazelrc_user_does_not_force_local_remote_cache_upload(self):
        rc_user = ROOT / ".bazelrc.user"
        if not rc_user.is_file():
            return
        active_lines = [
            line.strip()
            for line in rc_user.read_text(encoding="utf-8").splitlines()
            if line.strip() and not line.strip().startswith("#")
        ]
        self.assertFalse(
            any("--remote_cache=http://127.0.0.1" in line for line in active_lines),
            active_lines,
        )
        self.assertFalse(
            any("--remote_upload_local_results=true" in line for line in active_lines),
            active_lines,
        )


if __name__ == "__main__":
    unittest.main()
