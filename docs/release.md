# Versions and releases

The four ROS packages share one stable SemVer version. The standalone
`swerve_chassis_core` CMake project exports the same version. Release tags use
`vMAJOR.MINOR.PATCH`. Use a patch for compatible fixes, a minor for additive
public capabilities, and a major when a supported contract changes incompatibly.

Public contracts include the installed C++ headers and CMake target, ROS topics
and messages, launch arguments, and documented configuration and defaults.
See the [architecture](ARCHITECTURE.md) and [interface reference](CHASSIS_INTERFACE.md).

1. Open a preparation PR updating the four `package.xml` versions, the
   `swerve_chassis_core/CMakeLists.txt` version, and the
   [changelog](https://github.com/zz990099/swerve_gazebo_sim/blob/main/CHANGELOG.md).
2. Run `python3 tools/check_version.py` and `mkdocs build --strict`. Verify
   the CI jobs on the resulting `main` commit, including Jazzy/Harmonic and
   Humble/Fortress physical acceptance.
3. For changes to the MPPI contract or execution behavior, confirm the
   [downstream MPPI smoke test](VALIDATION.md#downstream-mppi-smoke-test) on the
   exact candidate SHA. Run MPPI's full benchmarks in the PR that updates its
   simulator dependency lock.
4. After maintainer approval, create the annotated release tag on the verified
   commit. Check the tag workflow and publish the source release with the
   changelog and links to its acceptance results.

```bash
python3 tools/check_version.py --tag "v${RELEASE_VERSION}"
```

Set `RELEASE_VERSION` to the package version when preparing a tag.
