#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Verify synchronized package, standalone core and release tag versions."""

import argparse
import re
import sys
from pathlib import Path
from xml.etree import ElementTree

PACKAGES = (
    "swerve_chassis_core",
    "swerve_chassis_msgs",
    "swerve_chassis_controller",
    "swerve_gazebo_sim",
)
VERSION = re.compile(r"(?:0|[1-9][0-9]*)(?:\.(?:0|[1-9][0-9]*)){2}")
CORE_PROJECT = re.compile(
    r"^\s*project\s*\(\s*swerve_chassis_core\s+VERSION\s+([^\s)]+)",
    re.IGNORECASE | re.MULTILINE,
)


def read_version(root):
    """Read all version declarations and return the shared version."""
    versions = {
        f"{package}/package.xml": ElementTree.parse(
            root / package / "package.xml"
        ).findtext("version")
        for package in PACKAGES
    }
    core = "swerve_chassis_core/CMakeLists.txt"
    match = CORE_PROJECT.search((root / core).read_text(encoding="utf-8"))
    versions[core] = match.group(1) if match else None
    invalid = [
        path for path, value in versions.items() if not VERSION.fullmatch(value or "")
    ]
    if invalid:
        raise ValueError(f"Missing or invalid version in {', '.join(invalid)}")
    if len(set(versions.values())) != 1:
        declarations = "\n".join(
            f"  {path} = {value}" for path, value in versions.items()
        )
        raise ValueError(f"Version declarations disagree.\n{declarations}")
    return versions[core]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", help="Release tag, such as v1.0.0")
    args = parser.parse_args()
    try:
        version = read_version(Path(__file__).resolve().parents[1])
        if args.tag is not None and args.tag != f"v{version}":
            raise ValueError(f"Release tag {args.tag!r} must be v{version}")
    except (OSError, ElementTree.ParseError, ValueError) as exc:
        print(exc, file=sys.stderr)
        return 1
    print(f"Consistent package version {version}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
