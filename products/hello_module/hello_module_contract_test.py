"""Contract test for the minimal hello_module secondary-development template."""

import unittest
from pathlib import Path


def _find_runtime_root() -> Path:
    candidates = [
        Path("products/hello_module/hello_module"),
        Path(__file__).resolve().parent / "hello_module",
    ]
    for candidate in candidates:
        if candidate.is_dir():
            return candidate.resolve()
    raise FileNotFoundError(f"hello_module runtime root not found in {candidates}")


class HelloModuleContractTest(unittest.TestCase):
    def test_template_registers_component_with_required_includes(self):
        source = (Path(__file__).resolve().parent / "hello_component.cc").read_text()
        self.assertIn('#include "cyber/component/component.h"', source)
        self.assertIn('#include "cyber/component/timer_component.h"', source)
        self.assertIn("CYBER_REGISTER_COMPONENT(HelloModule)", source)

    def test_runtime_layout_and_relative_paths(self):
        try:
            root = _find_runtime_root()
        except FileNotFoundError as exc:
            raise unittest.SkipTest(str(exc))
        for rel in (
            "bin/setup.bash",
            "bin/mainboard",
            "bin/cyber_launch",
            "lib/libhello_module_component.so",
            "dag/hello_module/hello_module.dag",
            "launch/hello_module/hello_module.launch",
            "conf/cyber.pb.conf",
        ):
            self.assertTrue((root / rel).exists(), f"missing {rel}")

        dag_text = (root / "dag/hello_module/hello_module.dag").read_text()
        self.assertNotIn("/apollo/", dag_text)
        self.assertIn("libhello_module_component.so", dag_text)


if __name__ == "__main__":
    unittest.main()
