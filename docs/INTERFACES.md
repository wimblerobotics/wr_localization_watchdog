# Interfaces

Topic and service names below are the defaults; most are parameters (see
[PARAMETERS.md](PARAMETERS.md)). The `/localization/*` outputs have fixed names; use ROS
remapping if you need others.

## Subscriptions

| Topic | Type | QoS | Notes |
|---|---|---|---|
| `odom_topic` (`/odom`) | `nav_msgs/Odometry` | depth 20 | Required |
| `wheel_odom_topic` | `nav_msgs/Odometry` | depth 20 | Optional; pose and twist |
| `visual_odom_topic` | `nav_msgs/Odometry` | depth 20 | Optional; diagnostics only |
| `amcl_pose_topic` (`/amcl_pose`) | `geometry_msgs/PoseWithCovarianceStamped` | depth 10 | Required |
| `heading_gyro_topic`, `imu_topics` | `sensor_msgs/Imu` | depth 50 | Optional; `angular_velocity` and `linear_acceleration` (with gravity) |
| `scan_topic` (`/scan`) | `sensor_msgs/LaserScan` | sensor data | When `scan_fit_enabled` |
| `map_topic` (`/map`) | `nav_msgs/OccupancyGrid` | reliable, transient local | When `scan_fit_enabled` |
| `global_seed_topic` (`/where_am_i/status`) | `std_msgs/String` (JSON) | depth 10 | When `global_seed_enabled`; see wr_where_am_i |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | depth 10 | Messages it did not publish are operator poses |
| `<action>/_action/status` for each `cancel_actions` entry | `action_msgs/GoalStatusArray` | action status default | Re-cancels goals accepted during recovery |

TF: `base_frame` → the scan's `frame_id`, looked up once (static mount assumed).

## Publications

| Topic | Type | QoS | Content |
|---|---|---|---|
| `/localization/recovery_active` | `std_msgs/Bool` | reliable, **transient local**, depth 1 | `true` from the start of recovery or a `verify` check until it ends. `false` at startup. **Your mission pauses on this** |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | depth 10 | Seeds: map frame, stamped with the latest odometry stamp, covariance [0], [7], [35] set |
| `/localization/relocalize_request` | `std_msgs/Bool` | depth 10 | `true` when a recovery starts (for tools that want an edge rather than a state) |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | depth 10 | 1 Hz health and every event (below) |
| `/localization/collision_event` | `diagnostic_msgs/DiagnosticArray` | depth 10 | Only the `Potential collision` events |

## Service and action clients

| Name | Type | Use |
|---|---|---|
| `nomotion_update_service` (`/request_nomotion_update`) | `std_srvs/Empty` | Every 0.5 s while recovering (AMCL scan update without motion) |
| `<action>/_action/cancel_goal` for each `cancel_actions` entry | `action_msgs/CancelGoal` | Cancel all goals (zero goal id and stamp) |
| `where_am_i_guess_service` (`/where_am_i/guess`) | `std_srvs/Trigger` | `verify` stage: ask for a fresh whole-map search |

Missing servers are tolerated: calls are skipped while `service_is_ready()` is false.

## Diagnostics

Every status is named `localization_watchdog: <event>`, with `hardware_id` from the
parameter. Values are strings in `KeyValue` pairs. When available, every event also
carries `map_x`, `map_y`, `map_yaw` (the latest AMCL pose) and `visual_odom_x/y`.

| Event | Level | When | Main values |
|---|---|---|---|
| `Health` | OK / WARN / ERROR | Every second. WARN while recovering or optional inputs are stale; ERROR when odometry (> 1 s) or AMCL (> 2 s) is stale | `recovery_stage`, `heading_disagreement_deg`, `gyro_bias_deg_s`, `heading_gyro_fresh`, `odom_age_s`, `amcl_age_s`, `visual_odom_age_s`, `<imu topic>_age_s` |
| `Potential collision` | WARN | Confirmed IMU shock | `source`, `acceleration_residual_mps2`, `angular_speed_rps`, `accel_x/y/z` |
| `Shock verified` | OK | A shock left localization consistent | the shock values plus `scan_fit_*` |
| `Localization recovery started` | WARN | A trigger fired; the message names it | trigger-specific, e.g. `translation_residual_m`, `distance_m`, `disagreement_rad`, `scan_fit_*` |
| `Localization seed published` | WARN | Each seed | `seed_x/y/yaw`, `propagation_source` (`wheel_odom`, `odom`, `none`, `where_am_i`, `+gyro_yaw`, `+scan_fit`), `propagated_distance_m`, `propagated_yaw_rad`, `xy_stddev_m`, `yaw_stddev_rad`, `attempt` |
| `Localization check started` | WARN | `verify` stage (where_am_i suspects AMCL) | `guess_x/y/yaw`, `room`, `fit`, `margin`, `amcl_fit`, `amcl_distance_m`, `operator_pick` |
| `Localization recovery restarted` | WARN | A global seed during an active recovery | as above |
| `Localization recovery complete` | OK | Recovery or check ended; the message says how | `duration_s`, `scan_fit_*` |
| `Localization recovery failed` | ERROR | Seeds exhausted (published once) | `seed_attempts` |
| `Heading disagreement dismissed` | OK | Gyro/wheel disagreement reset because the scan fits AMCL | `disagreement_rad`, `scan_fit_*` |

`scan_fit_*` values are `scan_fit_fraction` (fit at the pose), `scan_fit_best_fraction`,
`scan_fit_best_offset_m` and `scan_fit_best_dyaw_rad`.

To watch the events live:

```bash
ros2 topic echo /diagnostics --field status | grep -A2 "name: 'localization_watchdog" \
    | grep -v Health
```
