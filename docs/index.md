# Swerve Gazebo Sim

Simulate a four-module swerve chassis with independent steering and reversible
drive. The chassis takes body-frame `vx`, `vy` and yaw rate `wz` and publishes
encoder odometry and measured state.

| Support | ROS 2 | Gazebo | Ubuntu |
| --- | --- | --- | --- |
| Tier 1 | Jazzy | Harmonic | 24.04 |
| Compatibility | Humble | Fortress | 22.04 |

- [Install and run a demo](install.md)
- [Integrate a velocity controller](CHASSIS_INTERFACE.md)
- [Enable ideal localization for Nav2 tests](IDEAL_LOCALIZATION.md)
- [Run the independent chassis acceptance suite](VALIDATION.md)

[Swerve MPPI](https://github.com/zz990099/swerve_mppi) consumes the shared C++ core
and ROS state. For a reproducible MPPI run, import the exact simulator commit
listed in MPPI's `dependencies.repos`.
