"""Exercise two real Cyber components in source and relocated archives."""

import os
import shutil
import signal
import subprocess
import sys
import tarfile
import tempfile
import time
import unittest
from pathlib import Path

from python.runfiles import runfiles

INPUTS = sys.argv[1:]
del sys.argv[1:]


class ProductIntegrationTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="product-runtime-")
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        resolver = runfiles.Create()
        self.single, self.combined, self.archive = [
            Path(resolver.Rlocation(value)).resolve() for value in INPUTS
        ]
        self.environment = dict(os.environ)
        for key in (
            "WHEELOS_RUNTIME_ROOT",
            "APOLLO_ROOT_DIR",
            "CYBER_PATH",
            "PYTHONPATH",
            "LD_LIBRARY_PATH",
            "RUNFILES_DIR",
            "RUNFILES_MANIFEST_FILE",
        ):
            self.environment.pop(key, None)
        self.environment.update(
            CYBER_DOMAIN_ID=str(180 + os.getpid() % 40),
            CYBER_IP="127.0.0.1",
            GLOG_logtostderr="1",
        )

    def exercise(self, root, dags, expected):
        log = self.directory / "process.log"
        arguments = [item for dag in dags for item in ("-d", dag)]
        with log.open("w") as stream:
            process = subprocess.Popen(
                [
                    "bash",
                    "-c",
                    'source "$1/bin/setup.bash" && shift && exec mainboard "$@"',
                    "bash",
                    str(root),
                    *arguments,
                ],
                cwd=self.directory,
                env=self.environment,
                stdout=stream,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    text = log.read_text()
                    if all(marker in text for marker in expected):
                        break
                    if process.poll() is not None:
                        self.fail(f"product exited {process.returncode}:\n{text}")
                    time.sleep(0.1)
                else:
                    self.fail(f"missing output {expected}:\n{log.read_text()}")
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
                    self.fail(f"product did not stop gracefully:\n{log.read_text()}")
            self.assertEqual(process.returncode, 0, log.read_text())

    def test_single_and_composed_source_products(self):
        single = self.directory / "single source"
        combined = self.directory / "combined source"
        for source, destination in ((self.single, single), (self.combined, combined)):
            shutil.copytree(
                source,
                destination,
                symlinks=not (source / "bin/setup.bash").is_symlink(),
            )
        self.exercise(
            single, ["dag/alpha/component.dag"], ["PRODUCT_ALPHA alpha"]
        )
        self.exercise(
            combined,
            ["dag/alpha/component.dag", "dag/beta/component.dag"],
            ["PRODUCT_ALPHA alpha", "PRODUCT_BETA beta-product"],
        )

    def test_relocated_archive_runs_the_same_components(self):
        extracted = self.directory / "extracted"
        with tarfile.open(self.archive, "r:gz") as package:
            package.extractall(extracted)
        relocated = self.directory / "relocated runtime"
        shutil.move(extracted, relocated)
        self.exercise(
            relocated,
            ["dag/alpha/component.dag", "dag/beta/component.dag"],
            ["PRODUCT_ALPHA alpha", "PRODUCT_BETA beta-product"],
        )


if __name__ == "__main__":
    unittest.main()
