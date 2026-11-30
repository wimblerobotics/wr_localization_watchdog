# wr_localization_watchdog

A ROS 2 node that watches [Nav2 AMCL](https://docs.nav2.org/configuration/packages/configuring-amcl.html)
and steps in when localization goes wrong. It pauses navigation, reseeds AMCL near where
the robot really is, and resumes only when the laser scan confirms the new pose.

It was developed on Wimble Robotics' Titania, a house-patrol robot. There it has run many
unattended multi-loop patrols: a six-loop patrol with 168 of 168 waypoints, and starts
away from the dock that relocalized themselves. Nothing in the node is specific to that
robot. Every input is a ROS 2 topic you configure.

## What it catches

| Problem | How it is detected |
|---|---|
| AMCL jumps (to another hallway, through a wall) | AMCL's motion between updates disagrees with odometry's motion by > 0.40 m or > 20 deg |
| Odometry glitches (EKF jumps, encoder spikes) | An odometry step faster than the robot can drive |
| Bumps and collisions | IMU shock, **verified** by checking the scan against the map (a bump alone is not "lost") |
| Rotation the wheels did not see (a dock or obstacle twists the robot) | Gyro heading vs wheel heading disagree by 30 deg |
| Slow drift, or AMCL settling into a solid region of the map | The scan fits the map clearly better 0.15 m or more away, three checks in a row |
| AMCL itself unsure | Covariance above 0.5 m / 20 deg for 3 s |
| The robot is in the wrong place altogether (kidnapped, started away from the expected pose) | With [wr_where_am_i](https://github.com/wimblerobotics/wr_where_am_i): repeated confident whole-map guesses |

## What it does about it

1. Publishes `/localization/recovery_active = true` (latched) so your mission logic pauses.
2. Cancels every goal on the configured actions (`navigate_to_pose`,
   `navigate_through_poses`, and anything you add, such as `dock_robot`). It keeps
   cancelling new goals until recovery ends.
3. Waits until the robot is **still and level**. It then publishes a seed on
   `/initialpose`: the last trusted AMCL pose, carried forward by wheel odometry, with the
   heading from the gyro, snapped to the best local scan fit, and with an honest,
   **bounded** covariance.
4. Calls AMCL's `/request_nomotion_update` so the stationary filter keeps integrating
   scans.
5. Declares recovery finished only when AMCL is tight **and** the scan fits the map there,
   **and** the robot is stationary. Then it publishes `recovery_active = false`.
6. Reseeds wider (bounded) up to 3 times. After that it stays paused (stage `failed`)
   until AMCL converges or a person sets the pose. **It never calls AMCL global
   localization.** A confident wrong pose is worse than a paused robot.

## Quick start

```bash
cd ~/ros2_ws/src
git clone https://github.com/wimblerobotics/wr_localization_watchdog.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select wr_localization_watchdog
source install/setup.bash

# Copy the config, set the "YOUR ROBOT" section, then:
ros2 launch wr_localization_watchdog localization_watchdog.launch.py \
    params_file:=/path/to/your/localization_watchdog.yaml
```

The defaults work on a robot with `/odom`, `/amcl_pose`, `/scan`, `/map` and Nav2. Each
extra input you configure adds a check:

- **`wheel_odom_topic`:** raw wheel odometry, separate from the EKF.
- **`heading_gyro_topic`:** any IMU with a gyro and accelerometer, in any orientation.
- **`imu_topics`:** IMUs to watch for collision shocks.

**Read [docs/INTEGRATION.md](docs/INTEGRATION.md) before you rely on it.** Your mission
logic has to treat `recovery_active` as a pause, not a failure, and the AMCL settings
matter.

## Documentation

| Document | Contents |
|---|---|
| [docs/INTEGRATION.md](docs/INTEGRATION.md) | Step-by-step: requirements, config for your sensors, AMCL settings, launch, making your mission pause and resume, checking that it works |
| [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md) | The design: triggers, anchors and seed propagation, the heading gyro, the scan-to-map fit, convergence, the `wr_where_am_i` link |
| [docs/PARAMETERS.md](docs/PARAMETERS.md) | Every parameter, its default and why |
| [docs/INTERFACES.md](docs/INTERFACES.md) | Topics, services, actions and diagnostics events |
| [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) | Symptoms, causes, and how to tune from recorded runs |
| [docs/LESSONS_LEARNED.md](docs/LESSONS_LEARNED.md) | Approaches that looked right and failed. Read this if you are building something similar |

## Requirements

- ROS 2 with Nav2's AMCL. It was developed on ROS 2 Lyrical (Ubuntu 26.04), and uses only
  common message packages and `rclpy`.
- Python 3 with NumPy. There is deliberately **no SciPy dependency**: the node runs under
  the system interpreter.
- A 2D lidar and a static occupancy map with an unrotated origin.
- Odometry. Raw wheel odometry and a gyro are optional but strongly recommended.

## Tests

```bash
colcon test --packages-select wr_localization_watchdog && colcon test-result --verbose
```

The tests cover the decision logic with synthetic messages and a fake clock: residuals,
shock counting and verification, anchors and seed propagation, gyro heading, the scan
fit, convergence, the failed stage, and the `wr_where_am_i` interaction. A test also
checks that `config/localization_watchdog.yaml` lists every parameter with the node's
default.

## License

Apache-2.0. Copyright 2026 Wimble Robotics. Issues and pull requests are welcome on GitHub.
