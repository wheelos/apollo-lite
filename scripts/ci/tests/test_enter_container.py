"""Contract tests for shared Apollo-Lite / Agro container workspace mounting."""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


class EnterContainerContractTest(unittest.TestCase):
    def test_default_status_uses_apollo_lite_workspace(self):
        env = dict(os.environ)
        env.pop("WHEELOS_WORKSPACE_ROOT", None)
        result = subprocess.run(
            ["bash", "docker/enter_container.sh", "status"],
            cwd=ROOT,
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertIn(result.returncode, (0, 1))
        self.assertNotIn("WHEELOS_WORKSPACE_ROOT", result.stderr)

    def test_peer_product_workspace_override_is_accepted(self):
        with tempfile.TemporaryDirectory(prefix="agro-workspace-") as tmp:
            env = dict(os.environ, WHEELOS_WORKSPACE_ROOT=tmp)
            result = subprocess.run(
                ["bash", "docker/enter_container.sh", "status"],
                cwd=ROOT,
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertIn(result.returncode, (0, 1))
            self.assertNotIn(
                "WHEELOS_WORKSPACE_ROOT must name an existing", result.stderr
            )

    def test_compose_mounts_caches_outside_peer_product_workspace(self):
        compose = (ROOT / "docker/docker-compose.yml").read_text(encoding="utf-8")
        self.assertIn("${WHEELOS_ROOT}:/workspace", compose)
        self.assertIn("/home/builder/.cache/bazel/repo_cache", compose)
        self.assertIn("/home/builder/.cache/bazel/disk_cache", compose)
        self.assertNotIn("/workspace/.cache/bazel/", compose)

    def test_invalid_peer_product_workspace_is_rejected(self):
        env = dict(
            os.environ,
            WHEELOS_WORKSPACE_ROOT="/tmp/wheelos_missing_workspace_000",
        )
        result = subprocess.run(
            ["bash", "docker/enter_container.sh", "status"],
            cwd=ROOT,
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(result.returncode, 2)
        self.assertIn("WHEELOS_WORKSPACE_ROOT must name an existing", result.stderr)


if __name__ == "__main__":
    unittest.main()
