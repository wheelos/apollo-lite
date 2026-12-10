"""Exercise one core and recorder with FakeCAN and a synthetic sensor only."""

import fcntl
import json
import os
import posixpath
import pty
import select
import shutil
import signal
import struct
import subprocess
import sys
import tarfile
import tempfile
import termios
import time
import unittest
import uuid
from pathlib import Path

from python.runfiles import runfiles


class SystemIntegration(unittest.TestCase):
    def assert_shared_core(self, root, processes):
        libraries = list((root / "lib").glob("*libcyber_Ucore.so"))
        self.assertEqual(len(libraries), 1, libraries)
        expected = libraries[0].resolve()
        for process, executable in zip(
            processes, ("mainboard", "mainboard", "cyber_recorder")
        ):
            expected_executable = (root / "bin" / executable).resolve()
            members = []
            for entry in Path("/proc").iterdir():
                if not entry.name.isdigit():
                    continue
                try:
                    if os.getpgid(int(entry.name)) == process.pid and Path(
                        os.readlink(entry / "exe")
                    ).resolve() == expected_executable:
                        members.append(entry)
                except (FileNotFoundError, ProcessLookupError):
                    continue
            self.assertEqual(len(members), 1, (executable, members))
            mappings = set()
            for line in (members[0] / "maps").read_text().splitlines():
                fields = line.split(maxsplit=5)
                if len(fields) == 6 and fields[5].endswith("libcyber_Ucore.so"):
                    mappings.add(Path(fields[5]).resolve())
            if executable == "mainboard":
                self.assertEqual(mappings, {expected}, executable)
            else:
                self.assertTrue(mappings <= {expected}, executable)

    def command(self, root, *arguments):
        return [
            "bash",
            "-c",
            'source "$1/bin/setup.bash" && shift && exec "$@"',
            "bash",
            str(root),
            *map(str, arguments),
        ]

    def stop(self, process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
                self.fail("runtime did not shut down after SIGINT")

    def observe(self, root, environment, topics):
        master, slave = pty.openpty()
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 30, 180, 0, 0))
        process = subprocess.Popen(
            self.command(root, root / "bin/cyber_monitor"),
            env=dict(environment, TERM="xterm", TERMINFO="/lib/terminfo"),
            stdin=slave,
            stdout=slave,
            stderr=slave,
            start_new_session=True,
            preexec_fn=lambda: fcntl.ioctl(0, termios.TIOCSCTTY, 0),
        )
        output = b""
        try:
            deadline = time.monotonic() + 20
            while not all(topic.encode() in output for topic in topics):
                self.assertIsNone(process.poll(), output.decode(errors="replace"))
                self.assertLess(
                    time.monotonic(), deadline, output.decode(errors="replace")
                )
                if select.select([master], [], [], 0.2)[0]:
                    output += os.read(master, 65536)
            self.stop(process)
            self.assertEqual(process.returncode, 0)
        finally:
            self.stop(process)
            os.close(master)
            os.close(slave)

    def test_source_and_archive_share_one_core(self):
        resolver = runfiles.Create()
        source, probe, archive = [
            Path(resolver.Rlocation(argument)) for argument in sys.argv[1:]
        ]
        for variant in ("source", "archive"):
            with (
                self.subTest(variant=variant),
                tempfile.TemporaryDirectory(dir=os.environ["TEST_TMPDIR"]) as temporary,
            ):
                directory = Path(temporary)
                original = directory / "original"
                if variant == "source":
                    shutil.copytree(
                        source,
                        original,
                        symlinks=not (source / "bin/setup.bash").is_symlink(),
                    )
                else:
                    with tarfile.open(archive) as package:
                        for member in package.getmembers():
                            path = Path(member.name)
                            self.assertFalse(path.is_absolute() or ".." in path.parts)
                            if member.issym() or member.islnk():
                                link = member.linkname
                                self.assertFalse(posixpath.isabs(link))
                                base = (
                                    posixpath.dirname(member.name)
                                    if member.issym()
                                    else ""
                                )
                                target = posixpath.normpath(posixpath.join(base, link))
                                self.assertFalse(
                                    target == ".." or target.startswith("../")
                                )
                        package.extractall(original)
                root = directory / "relocated system"
                original.rename(root)
                for name in ("canbus_conf.pb.txt", "vehicle_param.pb.txt"):
                    self.assertTrue((root / "conf/vehicle" / name).is_file())
                model = root / "assets/models/example/model.engine"
                self.assertEqual(model.read_bytes(), b"model fixture\n")
                if variant != "source":
                    self.assertEqual(model.stat().st_mode & 0o777, 0o644)
                for tool in ("mainboard", "cyber_recorder", "cyber_monitor"):
                    self.assertTrue((root / "bin" / tool).is_file())
                identity = uuid.uuid4().hex[:12]
                chassis_topic = f"/system/test/{identity}/chassis"
                image_topic = f"/system/test/{identity}/image"
                flags = root / "conf/vehicle/vehicle.conf"
                flags.chmod(0o644)
                with flags.open("a") as output:
                    output.write(
                        f"\n--chassis_topic={chassis_topic}\n"
                        f"--control_command_topic=/system/test/{identity}"
                        "/unused_control\n"
                    )
                environment = dict(os.environ)
                for key in (
                    "WHEELOS_RUNTIME_ROOT",
                    "APOLLO_ROOT_DIR",
                    "CYBER_PATH",
                    "LD_LIBRARY_PATH",
                    "PYTHONPATH",
                    "RUNFILES_DIR",
                    "RUNFILES_MANIFEST_FILE",
                ):
                    environment.pop(key, None)
                environment.update(
                    CYBER_DOMAIN_ID=str(180 + int(identity[:4], 16) % 40),
                    CYBER_IP="127.0.0.1",
                    GLOG_logtostderr="1",
                    SYSTEM_TEST_SENSOR_TOPIC=image_topic,
                    TMPDIR=str(directory),
                )
                processes = []
                logs = []
                try:
                    for name, arguments in (
                        ("vehicle", ["start", "launch/vehicle/vehicle.launch"]),
                        ("sensor", ["start", "launch/sensors/synthetic.launch"]),
                        (
                            "recorder",
                            [
                                "record",
                                "-c",
                                chassis_topic,
                                image_topic,
                                "-o",
                                "./shared.record",
                                "-i",
                                "0",
                                "-m",
                                "0",
                            ],
                        ),
                    ):
                        log = directory / f"{name}.log"
                        logs.append(log)
                        tool = (
                            "cyber_recorder" if name == "recorder" else "cyber_launch"
                        )
                        with log.open("w") as output:
                            processes.append(
                                subprocess.Popen(
                                    self.command(
                                        root, root / "bin" / tool, *arguments
                                    ),
                                    cwd=directory,
                                    env=environment,
                                    stdout=output,
                                    stderr=subprocess.STDOUT,
                                    start_new_session=True,
                                )
                            )
                    self.observe(root, environment, [chassis_topic, image_topic])
                    time.sleep(0.5)
                    for process, log in zip(processes, logs):
                        self.assertIsNone(process.poll(), log.read_text()[-8000:])
                    self.assert_shared_core(root, processes)
                    # Stopping one launch must not stop the other module or recorder.
                    self.stop(processes[0])
                    self.assertEqual(
                        processes[0].returncode, 0, logs[0].read_text()[-8000:]
                    )
                    time.sleep(1)
                    for process, log in zip(processes[1:], logs[1:]):
                        self.assertIsNone(process.poll(), log.read_text()[-8000:])
                    self.stop(processes[2])
                    self.assertEqual(
                        processes[2].returncode, 0, logs[2].read_text()[-8000:]
                    )
                    records = list(directory.glob("shared.record*"))
                    self.assertEqual(len(records), 1, logs[2].read_text()[-8000:])
                    verified = subprocess.run(
                        self.command(
                            root, probe, records[0], chassis_topic, image_topic
                        ),
                        env=environment,
                        capture_output=True,
                        text=True,
                        timeout=15,
                    )
                    self.assertEqual(
                        verified.returncode, 0, verified.stdout + verified.stderr
                    )
                    counts = json.loads(verified.stdout)
                    self.assertGreater(
                        counts["last_image_time"] - counts["last_chassis_time"],
                        500_000_000,
                    )
                    self.stop(processes[1])
                    self.assertEqual(
                        processes[1].returncode, 0, logs[1].read_text()[-8000:]
                    )
                    self.assertIn("Cleanup Canbus component", logs[0].read_text())
                    self.assertIn("Cleanup synthetic sensor", logs[1].read_text())
                    print(
                        f"{variant}: one core/recorder; monitor saw both topics; "
                        f"{counts}"
                    )
                except (AssertionError, OSError, subprocess.SubprocessError):
                    for log in logs:
                        print(log.name, log.read_text()[-8000:], file=sys.stderr)
                    raise
                finally:
                    for process in reversed(processes):
                        self.stop(process)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
