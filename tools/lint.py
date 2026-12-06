#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Check source style with the ROS 2 Jazzy formatter and pinned Python tools."""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="Check formatting (default)")
    mode.add_argument(
        "--fix", action="store_true", help="Apply formatting before checks"
    )
    args = parser.parse_args()

    if (
        os.environ.get("ROS_DISTRO") != "jazzy"
        or shutil.which("ament_uncrustify") is None
    ):
        print(
            "Install ros-jazzy-ament-uncrustify and source /opt/ros/jazzy/setup.bash.",
            file=sys.stderr,
        )
        return 2

    root = Path(__file__).resolve().parents[1]
    cpp = ["swerve_chassis_core", "swerve_chassis_controller"]
    python = ["swerve_gazebo_sim", "tools"]
    black = [sys.executable, "-m", "black", "--workers", "1"]
    commands = []
    if args.fix:
        commands.append([*black, *python])
        # The wrapper reports formatting differences even when it applies them.
        subprocess.run(["ament_uncrustify", "--reformat", *cpp], cwd=root, check=False)
    commands.extend(
        [
            ["ament_uncrustify", *cpp],
            [*black, "--check", *python],
            [sys.executable, "-m", "ruff", "check", *python],
        ]
    )
    failed = False
    for command in commands:
        print(f"Running {' '.join(command)}", flush=True)
        failed |= subprocess.run(command, cwd=root, check=False).returncode != 0
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
