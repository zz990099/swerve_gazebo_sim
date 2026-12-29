# Validation

## Portable checks

```bash
cmake -S swerve_chassis_core -B build-core -DCMAKE_BUILD_TYPE=Release
cmake --build build-core -j2
ctest --test-dir build-core --output-on-failure
PYTHONPATH=swerve_gazebo_sim python3 -m pytest -q \
  swerve_gazebo_sim/test/test_model.py swerve_gazebo_sim/test/test_truth.py \
  swerve_gazebo_sim/test/test_localization.py
```

Core coverage includes 10,000 seeded inverse/forward round trips, coordinated
wheel residual, rate/speed/travel bounds, lateral startup, combined motion,
rotation, reversal, representation boundary, single-wheel zero, zero hold,
state restoration, stalled steering and exact SE(2) integration. Tests throw
on failure in release builds too (they do not rely on disabled `assert`).

## ROS and physical checks

After [building in a ROS workspace](install.md), run `colcon test` and
`colcon test-result --verbose`. The suite drives the C++ controller with
fake joint states and a controlled ROS clock. It checks combined velocity, timeout, recovery,
missing feedback, future timestamp tolerance, paused time and rollback.

Run physical acceptance from the built workspace with its overlay sourced.
The harness starts the demo, drives a stamped publisher and saves the logs.

```bash
python3 src/swerve_gazebo_sim/swerve_gazebo_sim/test/run_simulation.py \
  --gazebo-version gz --logs artifacts/chassis
```

The physical probe commands translation, lateral movement, rotation, simultaneous
vx/vy/wz, reversal across steering representations, and a zero-speed wheel.
After settling, independent Gazebo poses must match the requested constant twist
to 0.15 m / 0.10 rad over the observation interval. It also checks zero hold,
command-loss braking, recovery and demo teardown after controller death.
CI runs Jazzy/Harmonic and Humble/Fortress. Use `--gazebo-version ign` for
Fortress.

For a simulator result, record the simulator SHA, ROS and Gazebo versions, and
the acceptance log. Use downstream MPPI benchmarks for route tracking metrics.

## Downstream MPPI smoke test

The [downstream workflow](https://github.com/zz990099/swerve_gazebo_sim/actions/workflows/downstream-mppi.yaml)
runs on ROS 2 Jazzy and Gazebo Harmonic when the chassis packages, models,
configuration or launch files change. It builds a pinned MPPI revision with the
exact simulator checkout, including the tested merge commit for a pull request,
then runs straight FollowPath and cancellation on separate ROS domains with
Cyclone DDS and localhost discovery. Cancellation must reach measured standstill
without a chassis fault. The recorder checks feedback through braking.
The artifact records both source revisions, the simulator pull request head,
the ROS/Gazebo environment, startup conditions, process cleanup and test logs.
Run the same workflow manually for a candidate that does not match the path filters.
Update the MPPI revision in the workflow when adopting a new downstream baseline.

## Recorded implementation result — 2026-10-27

The previous motion-mode baseline was commit
`9358c96884d7fa4866cea7c053daa7a7cec82d8f`, validated by
[CI run 37631105628](https://github.com/zz990099/swerve_gazebo_sim/actions/runs/37631105628).
The continuous implementation commit was `634ca4624bc19dd6e404af3869c803d3dc2eb077`.
[CI run 40512445066](https://github.com/zz990099/swerve_gazebo_sim/actions/runs/40512445066):
Python/style/portable checks passed; both Humble/Fortress and Jazzy/Harmonic
built all four packages and reported **30 tests, 0 errors, 0 failures, 0 skipped**.
Both independent physical acceptance runs passed all seven motion cases, zero
hold, command loss, recovery and process-death teardown.

Selected independent-pose errors over approximately 1.5 s after settling:

| Environment | Body target vx, vy, wz | Position error (m) | Heading error (rad) |
| --- | --- | --- | --- |
| Humble / Fortress | 0.3, 0.15, 0.25 | 0.008308 | 0.001700 |
| Jazzy / Harmonic | 0.3, 0.15, 0.25 | 0.008302 | 0.001705 |
| Humble / Fortress | 0.075, -0.09, 0.3 (one wheel stationary) | 0.007211 | 0.010795 |
| Jazzy / Harmonic | 0.075, -0.09, 0.3 (one wheel stationary) | 0.007109 | 0.010677 |

Pure rotation heading error was about 0.03076 rad in both environments, within
the 0.10 rad gate; it is evidence of physical/model mismatch, not zero-error
tracking. These short settled intervals are not whole-route RMS metrics and
must not be presented as proof of MPPI improvement or real-hardware accuracy.
Full build/test and physical simulation logs are attached to the linked CI run.

Locally, standalone core install and a separate `find_package` consumer build
passed. Address/undefined-behavior sanitizer execution passed with leak detection
disabled because the execution sandbox does not permit LeakSanitizer's process
inspection. No leak-check claim is made.
