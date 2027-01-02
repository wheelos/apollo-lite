#!/usr/bin/env python3

###############################################################################
# Copyright 2019 The Apollo Authors. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
###############################################################################
"""
Start apollo smart recorder.

It lists all available disks mounted under /media, and prioritizes them in
order:
   - Disk#1. Largest NVME disk
   - Disk#2. Smaller NVME disk
   - ...
   - Disk#x. Largest Non-NVME disk
   - Disk#y. Smaller Non-NVME disk
   - /apollo. If no external disks are available

Run with '--help' to see more options.
"""

import argparse
import datetime
import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

import psutil


def shell_cmd(cmd, alert_on_failure=True):
    """Execute shell command and return (ret-code, stdout, stderr)."""
    print("SHELL > {}".format(cmd))
    proc = subprocess.Popen(
        cmd,
        shell=True,
        close_fds=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    ret = proc.wait()
    stdout = proc.stdout.read().decode("utf-8") if proc.stdout else None
    stderr = proc.stderr.read().decode("utf-8") if proc.stderr else None
    if alert_on_failure and stderr and ret != 0:
        sys.stderr.write("{}\n".format(stderr))
    return (ret, stdout, stderr)


class ArgManager(object):
    """Arguments manager."""

    def __init__(self):
        """Init."""
        self.parser = argparse.ArgumentParser(
            description="Manage apollo data recording."
        )
        self.parser.add_argument(
            "--start",
            default=False,
            action="store_true",
            help="Start recorder. It is the default "
            "action if no other actions are triggered. In "
            "that case, the False value is ignored.",
        )
        self.parser.add_argument(
            "--stop", default=False, action="store_true", help="Stop recorder."
        )
        self._args = None

    def args(self):
        """Get parsed args."""
        if self._args is None:
            self._args = self.parser.parse_args()
        return self._args


class DiskManager(object):
    """Disk manager."""

    def __init__(self):
        """Manage disks."""
        disks = []
        for disk in psutil.disk_partitions():
            if not disk.mountpoint.startswith("/media/"):
                continue
            available_size = DiskManager.disk_avail_size(disk.mountpoint)
            disks.append(
                {
                    "mountpoint": disk.mountpoint,
                    "available_size": available_size,
                    "is_nvme": disk.mountpoint.startswith(
                        "/media/apollo/internal_nvme"
                    ),
                }
            )
        # Prefer NVME disks and then larger disks.
        self.disks = sorted(
            disks,
            reverse=True,
            key=lambda disk: (disk["is_nvme"], disk["available_size"]),
        )

    @staticmethod
    def disk_avail_size(disk_path):
        """Get disk available size."""
        statvfs = os.statvfs(disk_path)
        return statvfs.f_frsize * statvfs.f_bavail


class Recorder(object):
    """Data recorder."""

    def __init__(self, args):
        """Init."""
        self.args = args
        self.disk_manager = DiskManager()

    def start(self):
        """Start recording."""
        if Recorder.is_running():
            Recorder.stop(self)
            print("Another smart recorder is running, stop now.")
        disks = self.disk_manager.disks
        disk_to_use = disks[0]["mountpoint"] if len(disks) > 0 else "/apollo"
        self.record_task(disk_to_use)

    def stop(self):
        """Stop recording."""
        shell_cmd('pkill --signal=SIGINT -f "smart_recorder"')

    @staticmethod
    def find_recorder_executable():
        """Return the selected recorder and optional config override."""
        repo_root = Path(__file__).resolve().parents[1]
        config_filename = "smart_recorder_config.pb.txt"
        source_conf = repo_root / "pkgs/tool_kit/roadlog/conf"
        source_config = source_conf / config_filename
        runtime_executable = shutil.which("smart_recorder")
        runtime_path = Path(runtime_executable) if runtime_executable else None
        if runtime_path and (
            (
                runtime_path.parent.name == "roadlog"
                and runtime_path.parent.parent.name == "modules"
            )
            or (
                runtime_path.parent.name == "runtime"
                and runtime_path.parent.parent.name == "scripts"
            )
        ):
            return runtime_executable, None
        candidates = [
            "/opt/apollo/neo/packages/apollo-data-dev/latest/bin/tools/"
            "roadlog/smart_recorder",
            "/opt/apollo/neo/packages/apollo-data-dev/latest/bin/tools/"
            "smart_recorder/smart_recorder",
        ]
        for recorder_exe in candidates:
            if Path(recorder_exe).exists():
                installed_conf = Path(recorder_exe).parent / "conf"
                installed_config = installed_conf / config_filename
                config = next(
                    (
                        path
                        for path in (installed_config, source_config)
                        if path.is_file()
                    ),
                    None,
                )
                if config is not None:
                    return recorder_exe, str(config)
        return None, None

    def record_task(self, disk):
        """
        Save roadlog runtime artifacts under a task-scoped root directory.
        """
        task_id = datetime.datetime.now().strftime("%Y-%m-%d-%H-%M-%S")
        task_dir = os.path.join(disk, "data/roadlog", task_id)
        print("Recording roadlog to {}".format(task_dir))
        log_dir = os.environ.get("GLOG_log_dir", os.path.join(os.getcwd(), "log"))
        os.makedirs(log_dir, exist_ok=True)
        log_file = os.path.join(log_dir, "smart_recorder.out")
        recorder_exe, config_path = Recorder.find_recorder_executable()
        if recorder_exe is None:
            print(
                "can't find smart_recorder! Select and build/install a runtime "
                "that includes the roadlog module."
            )
            sys.exit(-1)
        recorder_exe = shlex.quote(recorder_exe)
        task_dir = shlex.quote(task_dir)
        log_file = shlex.quote(log_file)
        recorder_args = ["--roadlog_root_dir={}".format(task_dir)]
        if config_path is not None:
            recorder_args.append(
                "--smart_recorder_config_filename={}".format(
                    shlex.quote(config_path)
                )
            )
        command = "nohup {} {} > {} 2>&1 &".format(
            recorder_exe, " ".join(recorder_args), log_file
        )
        shell_cmd(command)

    @staticmethod
    def is_running():
        """Test if the given process running."""
        _, stdout, _ = shell_cmd(
            "pgrep -f \"smart_recorder\" | grep -cv '^1$'",
            False,
        )
        # If stdout is the pgrep command itself, no such process is running.
        return stdout.strip() != "1" if stdout else False


def main():
    """Main entry."""
    arg_manager = ArgManager()
    args = arg_manager.args()
    recorder = Recorder(args)
    if args.stop:
        recorder.stop()
    else:
        recorder.start()


if __name__ == "__main__":
    main()
