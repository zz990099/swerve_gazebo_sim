# Install and run

Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic for the primary setup.
Start from an installed ROS 2 environment with `colcon` and an initialized
`rosdep`. Run these commands in your workspace.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p src
git clone https://github.com/zz990099/swerve_gazebo_sim.git src/swerve_gazebo_sim
rosdep update --rosdistro jazzy
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --packages-up-to swerve_gazebo_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch swerve_gazebo_sim demo_gz.launch.py
```

On Ubuntu 22.04 with ROS 2 Humble and Gazebo Fortress, source
`/opt/ros/humble/setup.bash`, use `--rosdistro humble` in the two rosdep commands,
and launch `demo_ign.launch.py`. Use `spawn_gz.launch.py` or `spawn_ign.launch.py`
to add the robot to an existing world. Use `--show-args` on the corresponding
launch entry point for the available namespace, model and odometry options.

## Send commands

The default receiver is `cmd_vel` with `geometry_msgs/msg/TwistStamped`.
Set the frame to the robot's body frame, normally `base_footprint`, and
use increasing stamps from the simulation clock. Stream a fresh zero command
at startup and after a fault so the chassis can recover once the wheels are
stopped. See the [interface reference](CHASSIS_INTERFACE.md) for timing details
and the [validation guide](VALIDATION.md) for a runnable stamped publisher.

Configuration defaults are in `swerve_gazebo_sim/config/swerve.yaml` inside
the repository. Copy that file and pass `config:=/absolute/path/to/copy.yaml`
to the launch command to override startup parameters. For interactive tests
with an unstamped publisher, set `control.command_type` to `unstamped` in
the copied file. In another terminal with the same workspace sourced, start
with a stream of zero commands.

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{}'
```

Replace the zero stream with a motion command.

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.3, y: 0.15}, angular: {z: 0.25}}'
```

Publish to the namespaced topic when spawning a named robot. See
[ideal localization](IDEAL_LOCALIZATION.md) for simulation-only `map -> odom`.
