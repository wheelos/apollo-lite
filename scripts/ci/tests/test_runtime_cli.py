"""Selection and process argument contracts for concise runtime commands."""

import importlib.util
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def load(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


cli = load(ROOT / "scripts/ci/apollo_runtime.py")


class RuntimeCliTest(unittest.TestCase):
    def test_runtime_product_builds_exact_label_without_generated_action_suffixes(
        self,
    ):
        argv = cli.command(
            [
                "build",
                "--product=//products/demo:runtime",
                "--config=product_demo",
                "--mode=dbg",
                "--show",
            ]
        )
        self.assertIn("cquery", argv)
        self.assertEqual(argv[2], "dev")
        self.assertIn("--config=product_demo", argv)
        self.assertIn("--config=dbg", argv)
        self.assertIn("//products/demo:runtime", argv)
        self.assertFalse(
            any(value.endswith(("_run", "_install", "_package")) for value in argv)
        )

    def test_runtime_product_rejects_ambiguous_or_escaping_selections(self):
        for selection in (
            "//products/../demo:runtime",
            "//products/./demo:runtime",
            "//products/demo",
            "//products/demo:runtime --config=other",
            "@foreign//products/demo:runtime",
        ):
            with self.subTest(selection=selection), self.assertRaises(SystemExit):
                cli.command(["build", "--product=" + selection])
        with self.assertRaises(SystemExit):
            cli.command(["run", "--product=//products/demo:runtime"])

    def test_build_requires_an_explicit_product_label(self):
        for arguments in (["build"], ["build", "--product=devkit-x86"]):
            with self.subTest(arguments=arguments), self.assertRaises(SystemExit):
                cli.command(arguments)

if __name__ == "__main__":
    unittest.main()
