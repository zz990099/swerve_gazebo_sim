# Contributing to Swerve Gazebo Sim

Open a short-lived branch from the latest `main` and submit a focused pull
request against `main`. Use a descriptive title and identify any changes to
the C++ API, ROS topics or messages, launch arguments, and configuration defaults.

## Build and validate

Use Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic for primary development.
The compatibility job covers ROS 2 Humble with Gazebo Fortress.

- Follow the [build instructions](README.md#build-and-run) to set up a ROS workspace.
- Use the [validation guide](docs/VALIDATION.md) for portable and ROS tests.
- Run independent chassis acceptance for changes affecting motion, timing, launch,
  or simulation behavior. Include the ROS and Gazebo versions with your results.
- Changes to the chassis packages, models, configuration or launch files trigger
  the downstream MPPI FollowPath smoke test. Include its result when reviewing
  changes to the MPPI contract or execution behavior.

## Source style

Use the default ROS 2 Jazzy `ament_uncrustify` rules for C++, as in Nav2.
Use the pinned Black and Ruff versions for Python. Run these commands from the
repository root.

```bash
sudo apt-get install ros-jazzy-ament-uncrustify python3-venv
source /opt/ros/jazzy/setup.bash
python3 -m venv .venv
.venv/bin/python -m pip install -r tools/requirements-lint.txt
.venv/bin/python tools/lint.py --check
```

Use `--fix` to apply C++ and Python formatting and then run all the checks.

## Documentation

Update the [documentation](docs/index.md) alongside public interface and
configuration changes. You can preview it locally with the same MkDocs version as CI.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r tools/requirements-docs.txt
.venv/bin/mkdocs build --strict
.venv/bin/mkdocs serve
```

## Review and merge

Sign each contribution with `git commit -s` using your name and email, as described
in the [Developer Certificate of Origin](https://developercertificate.org/).
Preserve existing attribution and sign-offs when carrying commits forward.

Fill out the PR template, address review findings, and confirm the checks on the
latest revision. Use squash merges for ordinary focused changes. Use a merge commit
when a downstream repository already pins a commit from the branch and that exact
commit needs to become part of `main`. To roll back a merged change, open a PR
with the revert and include the relevant validation results.

Report potential vulnerabilities privately using the [security policy](SECURITY.md).
