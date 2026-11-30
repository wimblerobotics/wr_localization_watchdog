# Parameters

All parameters of `localization_watchdog`, with their defaults. `config/localization_watchdog.yaml` lists the same values (a test keeps them in step). Angles are radians and variances are squared. The rationale for each value is in [HOW_IT_WORKS.md](HOW_IT_WORKS.md); the "Titania" numbers are measurements from the robot the defaults were tuned on.

Start by setting only the first group. Change the others when recorded runs show you why (see [TROUBLESHOOTING.md](TROUBLESHOOTING.md)).

## Inputs and outputs (set these for your robot)

| Parameter | Default | Meaning |
|---|---|---|
| `odom_topic` | `'/odom'` | Fused odometry (EKF output), or wheel odometry on a robot without an EKF. Required. |
| `wheel_odom_topic` | `''` | Raw wheel odometry with twist, independent of the EKF. Preferred for carrying the anchor forward; compared with the gyro. Same topic as `odom_topic` on a robot without an EKF. `''` disables. |
| `heading_gyro_topic` | `''` | `sensor_msgs/Imu` with gyro and accelerometer (including gravity), any mounting. Heading for seeds, external-rotation check, tilt. `''` disables. |
| `imu_topics` | `[]` | IMUs watched for collision shocks. Leave it out of the YAML to disable (an empty list cannot be written there). |
| `visual_odom_topic` | `''` | Optional visual odometry; only its age and position are reported in diagnostics. `''` disables. |
| `amcl_pose_topic` | `'/amcl_pose'` | AMCL's pose with covariance. |
| `scan_topic` | `'/scan'` | The laser scan used for the scan-to-map fit; normally the one AMCL uses. |
| `map_topic` | `'/map'` | The static map (transient-local QoS). Its origin must not be rotated. |
| `base_frame` | `'base_link'` | Robot base frame; the scan's mount pose is looked up in it once. |
| `fallback_scan_x_m` | `0.0` | Lidar x in `base_frame` if TF has no transform. |
| `fallback_scan_y_m` | `0.0` | Lidar y in `base_frame` if TF has no transform. |
| `fallback_scan_yaw_rad` | `0.0` | Lidar yaw in `base_frame` if TF has no transform. |
| `nomotion_update_service` | `'/request_nomotion_update'` | AMCL's `std_srvs/Empty` service that integrates a scan without motion. |
| `cancel_actions` | `[/navigate_to_pose, /navigate_through_poses]` | Every action that can move the base. Goals are cancelled at recovery start and re-cancelled while it lasts. Add `/dock_robot` for opennav_docking. |
| `hardware_id` | `'robot'` | `hardware_id` of every DiagnosticStatus the node publishes. |

## AMCL and odometry jumps

| Parameter | Default | Meaning |
|---|---|---|
| `max_localization_residual_m` | `0.4` | AMCL's motion between updates may differ from odometry's by at most this much. Above AMCL's normal corrections (Titania p99 0.038 m, max 0.086 m). |
| `max_localization_residual_rad` | 0.349066 (20.0 deg) | The same for rotation (Titania p99 4.7 deg, max 18 deg). |
| `max_odom_step_m` | `0.15` | Minimum odometry step treated as a jump, scaled up by `max_odom_speed_mps · dt + 0.05 m` for long gaps. |
| `max_odom_step_rad` | 0.349066 (20.0 deg) | The same for rotation, scaled by `max_odom_yaw_rate_rps · dt + 3 deg`. |
| `max_odom_speed_mps` | `0.8` | Faster than the robot can drive. Set above your Nav2 velocity limit. |
| `max_odom_yaw_rate_rps` | `2.5` | Faster than the robot can turn. |
| `external_pose_grace_s` | `3.0` | After an operator's `/initialpose`, AMCL jumps are ignored this long. |

## Shock detection and verification

| Parameter | Default | Meaning |
|---|---|---|
| `imu_accel_residual_mps2` | `4.0` | A sample counts when `||a| - g|` reaches this. Real bumps measured 4-23 m/s²; check your IMU's residual while driving. |
| `imu_angular_speed_rps` | `3.5` | Or when the angular speed reaches this (above any commanded rate). |
| `imu_trigger_samples` | `3` | Consecutive counting samples needed (rejects vibration spikes). |
| `imu_sample_gap_s` | `0.1` | Maximum gap between counting samples. |
| `shock_verify_delay_s` | `1.0` | Let the robot settle before the first check. |
| `shock_verify_window_s` | `4.0` | How long a shock is verified. |
| `shock_verify_period_s` | `0.5` | Scan-fit checks this often during verification. |
| `shock_trigger_count` | `2` | Displaced fits within the window that start recovery (one still displaced at the end also does). |

## AMCL covariance

| Parameter | Default | Meaning |
|---|---|---|
| `high_position_variance` | `0.25` | Position variance (m²) that counts as lost ... |
| `high_yaw_variance` | 0.121847 ((20.0 deg)²) | ... or this yaw variance (rad²) ... |
| `high_covariance_duration_s` | `3.0` | ... continuously for this long. |
| `trusted_position_variance` | `0.04` | An AMCL pose this tight (0.2 m std) can become the anchor. Set from your AMCL's distribution while correctly localized. |
| `trusted_yaw_variance` | 0.0685389 ((15.0 deg)²) | The same for yaw. |

## Scan-to-map fit

| Parameter | Default | Meaning |
|---|---|---|
| `scan_fit_enabled` | `true` | Turn off only if you have no usable scan or map; most protections depend on it. |
| `scan_fit_tolerance_m` | `0.1` | A beam fits when it ends within this of an occupied edge (about 4 cells at 2.5 cm). |
| `scan_fit_min_deficit` | `0.15` | Displaced: a fit at least this much better (fraction of beams) ... |
| `scan_fit_min_offset_m` | `0.15` | ... at least this far away. |
| `scan_fit_window_m` | `0.3` | Search window (±) around the pose; yaw is searched ±9 deg in 3 deg steps. |
| `scan_fit_monitor_period_s` | `2.0` | Idle monitor: one check this often. |
| `scan_fit_monitor_trigger_count` | `3` | Consecutive displaced checks that start recovery. |

## Heading gyro

| Parameter | Default | Meaning |
|---|---|---|
| `heading_disagreement_rad` | 0.523599 (30.0 deg) | Gyro-minus-wheel heading that starts recovery (an external twist). |
| `heading_disagreement_decay_s` | `30.0` | Leak time constant: slow drift from residual bias and wheel scale is forgiven. |
| `heading_fit_min_fraction` | `0.45` | The disagreement is dismissed when the scan fits AMCL at least this well ... |
| `heading_fit_max_dyaw_rad` | 0.0872665 (5.0 deg) | ... and the best nearby heading is within this. |
| `anchor_max_disagreement_rad` | 0.174533 (10.0 deg) | No anchor is recorded while the disagreement is larger. |
| `gyro_bias_time_constant_s` | `20.0` | Bias learning time constant while the wheels are still. |

## Seeding

| Parameter | Default | Meaning |
|---|---|---|
| `seed_settle_timeout_s` | `3.0` | Wait at most this long for the robot to be still and level before seeding. |
| `level_tilt_rad` | 0.0698132 (4.0 deg) | Level means within this of the learned level. |
| `stationary_linear_mps` | `0.03` | Still means below this on fused odometry, wheel odometry ... |
| `stationary_angular_rps` | `0.05` | ... and below this on them and the gyro. |
| `initial_pose_xy_stddev_m` | `0.3` | Base seed position std (about a typical post-bump error). |
| `initial_pose_yaw_stddev_rad` | 0.261799 (15.0 deg) | Base seed yaw std. |
| `seed_drift_fraction` | `0.1` | Seed std grows by this fraction of the distance (and turn) carried forward. |
| `seed_gyro_yaw_drift_fraction` | `0.03` | Gyro-based yaw std grows by this fraction of the turn (gyro/wheel turn ratio measured 0.975-1.003). |
| `max_seed_xy_stddev_m` | `1.0` | Cap: the cloud stays local. |
| `max_seed_yaw_stddev_rad` | 0.785398 (45.0 deg) | Cap for yaw. |
| `max_seed_attempts` | `3` | Seeds per recovery before the `failed` stage. Widths 0.30, 0.45, 0.60 m plus drift. |
| `cancel_delay_s` | `0.25` | Delay between `recovery_active = true` and cancelling, so missions see the pause first. |
| `nomotion_update_period_s` | `0.5` | Call AMCL's no-motion update this often while recovering. |

## Convergence

| Parameter | Default | Meaning |
|---|---|---|
| `recovery_minimum_s` | `2.0` | Recovery never completes sooner. |
| `recovery_position_variance` | `0.0225` | Path A: AMCL tighter than this (0.15 m std), clearly tighter than the 0.30 m seed ... |
| `recovery_yaw_variance` | 0.0685389 ((15.0 deg)²) | ... and this yaw ... |
| `recovery_stable_samples` | `5` | ... on this many consecutive updates, robot still, scan fit not displaced. |
| `recovery_fit_period_s` | `1.0` | Path B (loose cloud, scan confirms the mean): one check this often ... |
| `recovery_fit_samples` | `3` | ... this many in a row ... |
| `recovery_fit_max_deficit` | `0.08` | ... with the fit within this of the best nearby fit ... |
| `recovery_fit_min_fraction` | `0.25` | ... at least this fraction of beams fitting ... |
| `recovery_fit_max_position_stddev_m` | `0.35` | ... AMCL std at most this (a cloud, not a spread) ... |
| `recovery_fit_max_yaw_stddev_rad` | 0.436332 (25.0 deg) | ... and this ... |
| `recovery_fit_max_seed_yaw_error_rad` | 0.349066 (20.0 deg) | ... and AMCL's heading within this of the seed's (rejects rotated aliases). |
| `local_recovery_timeout_s` | `8.0` | Time for one seed to converge before a wider reseed. |

## wr_where_am_i link

| Parameter | Default | Meaning |
|---|---|---|
| `global_seed_enabled` | `true` | Listen to `wr_where_am_i` verdicts. |
| `global_seed_topic` | `'/where_am_i/status'` | Its status topic (JSON in `std_msgs/String`). |
| `where_am_i_guess_service` | `'/where_am_i/guess'` | Its on-demand search service, used by the `verify` stage. |
| `global_seed_min_fit` | `0.6` | A verdict is confident with a fit at least this ... |
| `global_seed_min_margin` | `0.1` | ... and a lead at least this over the best rival (operator picks are always confident). |
| `global_seed_count` | `2` | Agreeing confident `amcl_suspect` verdicts needed before seeding at the guess. |
| `global_seed_agree_m` | `0.3` | Two guesses agree within this distance ... |
| `global_seed_agree_rad` | 0.261799 (15.0 deg) | ... and this heading. |
| `global_seed_xy_stddev_m` | `0.15` | Seed position std at a where_am_i guess. |
| `global_seed_yaw_stddev_rad` | 0.0872665 (5.0 deg) | Seed yaw std at a where_am_i guess. |
| `global_seed_cooldown_s` | `30.0` | At most one global seed this often (operator picks excepted). |
| `where_am_i_veto_age_s` | `25.0` | A confident guess vetoes anchors and completion this long ... |
| `where_am_i_veto_distance_m` | `0.5` | ... while it is farther than this from AMCL. |
| `verify_period_s` | `2.0` | `verify` stage: ask `/where_am_i/guess` this often once still. |
| `verify_max_checks` | `3` | Unconfirmed answers before resuming. |
| `verify_timeout_s` | `30.0` | `verify` resumes after this long regardless. |
| `verify_request_timeout_s` | `5.0` | A guess call unanswered this long is abandoned and retried. |
| `verify_cooldown_s` | `60.0` | After a `verify` without a seed, no new one starts this soon (an operator pick skips it). |
