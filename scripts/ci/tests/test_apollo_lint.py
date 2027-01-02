"""Exercise standalone apollo_lint.sh without compiling Apollo."""

import json
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


class LintWrapperTest(unittest.TestCase):
    def test_cpp_lint_runs_standalone_and_propagates_failure(self):
        for exit_code in (0, 1):
            with (
                self.subTest(exit_code=exit_code),
                tempfile.TemporaryDirectory() as directory,
            ):
                root = Path(directory)
                capture = root / "arguments.json"
                cpp = "pkgs/hardware/camera/camera_component.cc"
                git = root / "git"
                git.write_text(
                    "#!/usr/bin/env python3\n"
                    "import os, sys\n"
                    "if sys.argv[1] == 'diff':\n"
                    f"    print({cpp!r})\n"
                    "else:\n"
                    f"    os.execv({shutil.which('git')!r}, ['git', *sys.argv[1:]])\n"
                )
                git.chmod(0o755)
                cpplint = root / "cpplint"
                cpplint.write_text(
                    "#!/usr/bin/env python3\n"
                    "import json, os, sys\n"
                    "with open(os.environ['LINT_ARGUMENTS'], 'w') as stream:\n"
                    "    json.dump(sys.argv[1:], stream)\n"
                    f"sys.exit({exit_code})\n"
                )
                cpplint.chmod(0o755)
                bazel = root / "bazel"
                bazel.write_text(
                    "#!/bin/sh\n" f"touch {str(root / 'bazel-invoked')!r}\n" "exit 1\n"
                )
                bazel.chmod(0o755)
                env = dict(os.environ)
                env.update(
                    PATH=f"{root}:{env['PATH']}",
                    LINT_ARGUMENTS=str(capture),
                    USE_GPU_TARGET="0",
                )
                result = subprocess.run(
                    [
                        "bash",
                        "scripts/ci/apollo_lint.sh",
                        "--cpp-lint",
                        "--diff",
                        "HEAD",
                    ],
                    cwd=ROOT,
                    env=env,
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(
                    result.returncode, exit_code, result.stdout + result.stderr
                )
                self.assertEqual(
                    json.loads(capture.read_text()),
                    [
                        "--extensions=c,cc,cpp,h,hpp",
                        "--repository=pkgs/hardware/camera",
                        cpp,
                    ],
                )
                self.assertFalse((root / "bazel-invoked").exists())


if __name__ == "__main__":
    unittest.main()
