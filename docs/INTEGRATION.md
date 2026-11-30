# Adding the watchdog to your robot

This guide takes a ROS 2 robot that already localizes with Nav2 AMCL and adds the
watchdog. Budget an afternoon. Most of it is steps 2 and 6: telling the watchdog what
your sensors are, and making your mission logic pause instead of fail.

- [0. Checklist](#0-checklist)
- [1. Install](#1-install)
- [2. Configure your inputs](#2-configure-your-inputs)
- [3. Configure AMCL](#3-configure-amcl)
- [4. Check TF and the map](#4-check-tf-and-the-map)
- [5. Launch it](#5-launch-it)
- [6. Make your mission pause and resume](#6-make-your-mission-pause-and-resume)
- [7. Check that it works](#7-check-that-it-works)
- [8. Add global relocalization (wr_where_am_i)](#8-add-global-relocalization-wr_where_am_i)

## 0. Checklist

| You need | Why | Without it |
|---|---|---|
| Nav2 AMCL on a static map | The watchdog reseeds it on `/initialpose` and calls `/request_nomotion_update` | Nothing to watch. Do not run the watchdog with SLAM |
| `/amcl_pose` | Pose and covariance | Required |
| Odometry (`nav_msgs/Odometry`) | Motion between AMCL updates, stillness, seed propagation | Required |
| The laser scan AMCL uses, and `/map` | Scan-to-map fit: the independent opinion of the pose | Scan checks off (`scan_fit_enabled: false`). Much weaker |
| TF from `base_frame` to the lidar frame | To place the scan on the map | Falls back to the `fallback_scan_*` parameters |
| Raw wheel odometry (optional) | Seed propagation independent of the EKF; compared with the gyro | Seeds use `odom_topic`; no heading-disagreement check |
| An IMU with gyro and accelerometer (optional) | Heading the wheels cannot see; tilt and stillness | No heading check; seed yaw from odometry |
| IMUs for shock detection (optional) | Bumps trigger a scan check | No shock checks; the scan monitor still catches the result within about 6 s |

## 1. Install

```bash
cd ~/ros2_ws/src
git clone https://github.com/wimblerobotics/wr_localization_watchdog.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select wr_localization_watchdog
source install/setup.bash
ros2 pkg executables wr_localization_watchdog     # -> localization_watchdog
```

The only non-ROS dependency is NumPy. Keep it that way if you modify the node. The colcon
entry point runs under the system Python (`/usr/bin/python3`), not your virtualenv, so a
SciPy import that works in your shell can kill the node at startup on the robot. That
happened once on Titania, for a whole patrol.

## 2. Configure your inputs

Copy `config/localization_watchdog.yaml` into your own bringup package and edit the
`YOUR ROBOT` section. Leave the rest at the defaults until you have recorded runs to
tune from (see [TROUBLESHOOTING.md](TROUBLESHOOTING.md)).

### Odometry

Find your setup in this table:

| Your robot | `odom_topic` | `wheel_odom_topic` |
|---|---|---|
| Wheel odometry only (e.g. `diff_drive_controller`), no EKF | the wheel odometry topic | **the same topic** |
| EKF (`robot_localization`) fusing wheel odometry only | the EKF output (often `/odometry/filtered` or `/odom`) | the raw wheel odometry topic |
| EKF fusing wheels **and** IMU yaw | the EKF output | the raw wheel odometry topic. It must not be the EKF output, or the gyro check compares the gyro with itself |
| No separate wheel odometry available | the odometry you have | `''` (disables the heading check) |

`wheel_odom_topic` must carry twist (`twist.twist.linear.x`, `twist.twist.angular.z`) as
well as pose. The watchdog uses the twist to decide whether the robot is still.

### Heading gyro

`heading_gyro_topic` is any `sensor_msgs/Imu` with:

- `angular_velocity` in rad/s, about 50 Hz or faster;
- `linear_acceleration` **including gravity**. The watchdog finds "up" from gravity and
  integrates the gyro about it, so **mounting orientation does not matter** and you
  never enter axes or signs. An IMU that publishes gravity-free ("linear" or "free")
  acceleration reads about 0 at rest and the gyro is ignored;
- continuous time stamps. A gap over 0.1 s restarts the integration, and a seed then
  takes its yaw from odometry instead.

The gyro bias is learned while the wheels are still, so a cheap MEMS gyro is fine. Titania
uses a camera IMU with about 0.1-0.27 deg/s bias. You do **not** need to fuse the gyro in
your EKF. A biased gyro fused into an EKF slowly rotates the odom frame at rest, which is
one reason the watchdog keeps its own copy.

### Shock IMUs

`imu_topics` lists IMUs to watch for collisions, using the same message requirements. A
shock needs `||a| - g| >= 4.0 m/s²` on three samples within 0.10 s, or an angular speed of
at least 3.5 rad/s. Before relying on it, record your IMU at rest and while driving
normally, and check its `|a|`. Titania's camera IMU reads |g| as 11.17 m/s², a 14 % scale
error, so its normal driving residual was already about 1.3 m/s². If yours is noisier,
raise `imu_accel_residual_mps2`.

A shock does **not** start a recovery. It starts a 4 s check of the scan against the map,
and only a mismatch (or poor AMCL covariance) starts a recovery. False shocks therefore
cost nothing but a log line.

### Actions to cancel

`cancel_actions` lists **every action that can move the base**. The defaults are
`/navigate_to_pose` and `/navigate_through_poses`. Add `/dock_robot` if you use
`opennav_docking`, and any custom motion actions. While recovery is active the watchdog
cancels new goals on these too. This matters: Nav2's docking server re-sends its staging
goal after a cancel.

### Scan and map

`scan_topic` should be the scan AMCL uses. Leave `scan_fit_enabled: true`. The scan
check is what tells a bump from a delocalization, rejects wrong convergence, and lets a
cluttered room finish recovery.

## 3. Configure AMCL

These AMCL settings worked with the watchdog on Titania. Each line explains its reason.

```yaml
amcl:
  ros__parameters:
    # Random-particle injection made AMCL jump several metres when a sparse
    # hallway opened into a room. The watchdog's bounded reseed replaces it.
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    laser_model_type: likelihood_field
    # 0.005 rad over-corrected map->odom during turns.
    update_min_a: 0.05
    update_min_d: 0.01
    # A widened local cloud needs room; cheap at 20 Hz with 60 beams.
    min_particles: 750
    max_particles: 2000
    max_beams: 60
    laser_likelihood_max_dist: 2.0
    # Start from a known pose (e.g. the dock) or publish /initialpose at startup.
    set_initial_pose: true
```

Two rules matter more than any number:

1. **Never call AMCL's `/reinitialize_global_localization`**, from a behavior tree, a
   recovery, or anywhere else. In a building with repeated structure a global search is a
   coin toss, and its answer is a *confident* wrong pose. On Titania a single global
   reinitialization put the robot 10.6 m away, in another room. Use `wr_where_am_i` for
   the start-anywhere case; it only acts on repeated, confident, unambiguous matches.
2. The watchdog calls `request_nomotion_update` (`nomotion_update_service`). Nav2 AMCL
   provides it. If AMCL runs in a namespace, set the full name.

## 4. Check TF and the map

- `ros2 run tf2_ros tf2_echo base_link <your lidar frame>` must print a transform. The
  watchdog assumes a level, planar lidar. Only x, y and yaw are used, so an upside-down
  lidar must appear in TF with roll = pi.
- The map origin must not be rotated (`origin: [x, y, 0.0]` in the map YAML). With a
  rotated origin the node logs an error and disables the scan checks.
- The map is read with transient-local QoS, the `map_server` default. Occupied means
  `>= 65`.

## 5. Launch it

Start the watchdog after AMCL. Either use the package launch file:

```python
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

watchdog = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('wr_localization_watchdog'), 'launch',
        'localization_watchdog.launch.py'])),
    launch_arguments={
        'params_file': PathJoinSubstitution([
            FindPackageShare('my_robot_bringup'), 'config', 'localization_watchdog.yaml']),
        'use_sim_time': 'false',
    }.items(),
)
```

or add the node directly:

```python
from launch_ros.actions import Node

Node(package='wr_localization_watchdog', executable='localization_watchdog',
     name='localization_watchdog', output='screen',
     parameters=[watchdog_params_file, {'use_sim_time': use_sim_time}])
```

Do not start it in SLAM / mapping mode: it needs AMCL and a static map.

## 6. Make your mission pause and resume

This is the step that matters most and is easiest to get wrong. During recovery the
watchdog **cancels your navigation goals**. If your mission (patrol, behavior tree,
delivery script) treats a cancel as failure, every bump becomes a failed mission. If it
treats `/initialpose` as "an operator relocalized me, stop", every seed stops it.

Your mission needs to do four things:

1. **Subscribe to `/localization/recovery_active`** (`std_msgs/Bool`) with **reliable,
   transient-local** QoS, so a late subscriber still gets the current state.
2. **While it is true, do not send goals.** A goal that ends `CANCELED` while it is true
   is a *pause*: keep the target, do not count a retry, and re-send the same target when
   it goes false. The watchdog publishes `true` 0.25 s before it cancels
   (`cancel_delay_s`), so your mission sees the pause before the cancel arrives.
3. **Ignore `/initialpose` while it is true.** Those messages are the watchdog's seeds.
4. **Alert a person if it stays true too long.** Titania's patrol faults after 120 s. The
   watchdog's `failed` stage means "I could not fix this; set the pose by hand".

Optionally, before starting a mission, wait until `/localization/recovery_active` has a
publisher. That proves the watchdog is running.

### Python (rclpy)

```python
from action_msgs.msg import GoalStatus
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        self.recovering = False
        self.paused_target = None
        self.create_subscription(Bool, '/localization/recovery_active',
                                 self.on_recovery, LATCHED)

    def on_recovery(self, msg):
        was_recovering, self.recovering = self.recovering, msg.data
        if was_recovering and not msg.data and self.paused_target is not None:
            target, self.paused_target = self.paused_target, None
            self.send_goal(target)            # resume the same waypoint

    def on_goal_result(self, target, status):
        if status == GoalStatus.STATUS_CANCELED and self.recovering:
            self.paused_target = target       # a pause, not a failure
            return
        ...                                   # normal success / failure handling
```

### C++ (rclcpp)

```cpp
recovery_sub_ = create_subscription<std_msgs::msg::Bool>(
  "/localization/recovery_active", rclcpp::QoS(1).reliable().transient_local(),
  [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
    const bool was_recovering = recovering_;
    recovering_ = msg->data;
    if (was_recovering && !recovering_ && paused_target_) {
      sendGoal(*paused_target_);
      paused_target_.reset();
    }
  });
```

### Behavior trees

In a BehaviorTree.CPP mission tree, put a condition node `LocalizationNotRecovering`
(true when the latest `recovery_active` is false) in front of each navigation action, and
make the waypoint loop wait and retry the same waypoint rather than fail. Do not put
`reinitialize_global_localization` in any Nav2 recovery tree.

### Nav2's own recovery behaviors

Nav2's stock recovery tree spins in place when planning fails. A robot that is caught (on
a threshold, a cable, a chair leg) and spinning generates shock after shock, and every
spin is a chance for wheel slip. Titania replaced the stock tree with a gentler one:
clear the costmaps, wait 2 s, back up 0.12 m at 0.05 m/s, then spin 90 deg at most
0.6 rad/s. That removed most of its unnecessary recoveries.

## 7. Check that it works

With the robot localized and still:

```bash
ros2 topic echo --once /localization/recovery_active          # data: false
ros2 topic echo /diagnostics | grep -A3 "localization_watchdog: Health"
```

The `Health` status appears once a second. It is `OK` when the inputs are fresh, and
`ERROR 'required localization input is stale'` if odometry or AMCL stops. Then check:

| Test | Do | Expect (in the node's log and `/diagnostics`) |
|---|---|---|
| Startup | Start everything | `Scan-fit map ready (W x H)` and no stale-input errors after 5 s |
| Gyro | Turn the robot 90 deg in place | No `heading disagreement` trigger. The `heading_disagreement_deg` health value stays within a few degrees |
| Bump | Tap the robot firmly (with shock IMUs) | `Potential collision`, then `Shock verified: localization still consistent` |
| Small displacement | With the robot still, set an RViz "2D Pose Estimate" about 0.25 m away from the truth (the scan check searches ±0.30 m) | Within about 6-10 s, `sustained scan/map mismatch`, a seed `refined by scan fit`, then `Localization recovery complete` near the true pose |
| Pause and resume | Run your mission and repeat the displacement test while it drives | The goal is cancelled, the mission waits, and it resumes the same target after recovery |

An RViz pose estimate is treated as authoritative: the watchdog drops its anchor and
does not argue with it. That is why the displacement test relies on the scan monitor to
notice the error, as it would after real drift.

## 8. Add global relocalization (wr_where_am_i)

The watchdog alone recovers from *local* errors: bumps, slips, twists and drift. It does
not know where the robot is if it was started somewhere unexpected, or carried to another
room. [wr_where_am_i](https://github.com/wimblerobotics/wr_where_am_i) searches the whole
map and publishes verdicts; the watchdog listens on `global_seed_topic` and reseeds AMCL
from repeated confident ones. Install it and launch both with its
`localization_recovery.launch.py`. Its INTEGRATION.md covers the rest.
