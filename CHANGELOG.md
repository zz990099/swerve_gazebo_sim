# Changelog

## Unreleased

### Changed

- Allow separate future timestamp tolerances for stamped velocity commands and
  joint feedback. The bundled Gazebo configuration uses 30 ms, and older
  configurations default to 10 ms.
- Compare source timestamps at nanosecond precision.

## 1.0.0 package baseline

- Introduce the continuous four-wheel chassis interface for body-frame
  `vx`, `vy`, and `wz`, with encoder odometry and watchdogs.
- Export the standalone C++17 chassis core and provide Gazebo Harmonic and
  Fortress launch entry points.
- Provide optional ground-truth `map -> odom` and an independent simulated IMU.

See the [chassis interface](docs/CHASSIS_INTERFACE.md) and
[validation history](docs/VALIDATION.md).
