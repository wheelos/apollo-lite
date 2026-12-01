"""Verify customer previews against real Bazel analysis in the dev container."""

import subprocess
import unittest


class ProductProfileTest(unittest.TestCase):
    def preview(self, *args):
        return subprocess.run(
            ["bash", "apollo.sh", "build", *args, "--show"],
            capture_output=True,
            text=True,
            check=False,
        )

    def test_product_shows_effective_choices_and_output_roots_without_actions(self):
        result = self.preview("--product=devkit-x86")
        self.assertEqual(result.returncode, 0, result.stderr)
        for expected in [
            "Compute: CPU",
            "Mode: opt",
            '"gnss": "huace"',
            '"vehicle": "devkit"',
            '"lidar_livox": False',
            "Modules: rtk_localization, open_space_planning, control",
            "modules/rtk_localization/librtk_localization_component.so",
            "modules/open_space_planning/libopen_space_planning_component.so",
        ]:
            self.assertIn(expected, result.stdout)
        self.assertIn("0 total actions", result.stderr)
        self.assertNotIn("Done building", result.stdout + result.stderr)

    def test_debug_preview_uses_effective_mode_override(self):
        result = self.preview("--product=devkit-x86", "--mode=dbg")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Mode: dbg", result.stdout)
        self.assertIn("0 total actions", result.stderr)

    def test_alternative_product_selects_ndt_and_public_road_planning(self):
        result = self.preview("--product=devkit-x86-ndt")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Modules: ndt_localization, planning, control", result.stdout)
        self.assertNotIn("librtk_localization_component.so", result.stdout)
        self.assertNotIn("libopen_space_planning_component.so", result.stdout)

    def test_canonical_low_speed_runtime_product_targets_analyze_without_actions(self):
        for label, config in [
            ("//products/low_speed:devkit_x86", "product_devkit-x86"),
            ("//products/low_speed:devkit_x86_ndt", "product_devkit-x86-ndt"),
        ]:
            with self.subTest(label=label):
                result = self.preview(f"--product={label}", f"--config={config}")
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn(label, result.stdout)
                self.assertNotIn("Done building", result.stdout + result.stderr)

    def test_roadlog_is_an_opt_in_module_of_the_low_speed_runtime(self):
        target = "deps(//products/low_speed:devkit_x86)"
        common_options = [
            "bazelisk",
            "cquery",
            "--config=dev",
            "--config=cpu",
            "--config=opt",
            "--config=product_devkit-x86",
            "--output=label",
        ]
        for config, expected in [
            (None, False),
            ("low_speed_roadlog", True),
        ]:
            options = list(common_options)
            if config:
                options.append(f"--config={config}")
            result = subprocess.run(
                [*options, target],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual("roadlog:roadlog" in result.stdout, expected)

    def test_custom_module_typo_fails_in_analysis(self):
        result = self.preview("--modules=rtk_localiztion", "--compute=cpu")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Unknown algorithm modules", result.stderr)
        self.assertNotIn("Done building", result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
