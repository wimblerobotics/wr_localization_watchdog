# Troubleshooting and tuning

## Record first

Tune from recordings, not from memory. Record at least:

```bash
ros2 bag record /diagnostics /amcl_pose /initialpose /localization/recovery_active \
    /odom <wheel odom> <imu topics> /scan /map /tf /tf_static /where_am_i/status
```

Every watchdog decision is a `/diagnostics` event with its numbers (see
[INTERFACES.md](INTERFACES.md)). Start from the event's timestamp and look at the inputs
around it.

## Symptoms

| Symptom | Likely cause | What to do |
|---|---|---|
| Health is `ERROR: required localization input is stale` | `odom_topic` or `amcl_pose_topic` wrong, or AMCL not publishing (it publishes only after moving `update_min_d`/`update_min_a`, or on a nomotion update) | Check the topic names; drive a little. The check starts 5 s after startup |
| Health `WARN: optional ... stale` | An `imu_topics` or `visual_odom_topic` entry has no data | Fix or remove the topic |
| `Rotated map origins are not supported` | The map YAML origin has a non-zero yaw | Re-save the map with yaw 0 |
| Every shock starts recovery directly, never `Shock verified` | No map or no fresh scan (`scan_fit` not ready) | Check `scan_topic`, that the map arrives (log: `Scan-fit map ready`) and the scan rate |
| `Potential collision` while driving normally | IMU noisier, or its scale error larger, than the 4.0 m/s² threshold allows | Record `||a| − g|` while driving; set `imu_accel_residual_mps2` above its p99 |
| `sustained scan/map mismatch` in one place, again and again | The map is wrong there (moved furniture, a door drawn closed), or the lidar mount pose is wrong | Fix the map. Check TF base→lidar (the log prints nothing for TF; compare a scan overlay in RViz) |
| Scan-fit numbers low everywhere (< 0.3) | Lidar mount wrong in TF (wrong yaw is common), or the lidar sees mostly furniture | Check the TF; a lidar above the furniture works best |
| `gyro/wheel heading disagreement` during normal turns | `heading_gyro_topic` IMU without gravity in `linear_acceleration`, or `wheel_odom_topic` set to an EKF output that already contains this gyro, or wheel slip on this floor | Check the IMU message at rest (`|a|` ≈ 9.8). Use raw wheel odometry. Health value `heading_disagreement_deg` shows the trend |
| Recovery starts but never seeds | No anchor yet: AMCL never reached `trusted_*` covariance since startup or since an operator pose | Look at AMCL covariance while correctly localized. If its median std is above 0.2 m, raise `trusted_position_variance` to about its p90² |
| Recovery seeds but does not complete; reseeds; `failed` | AMCL cannot tighten (clutter, too few particles), the scan disagrees, or where_am_i vetoes | The `Localization seed published` events show where it seeded; compare with where the robot was. Check the `scan_fit_*` values. A where_am_i veto logs "not accepting the AMCL pose" |
| Recovery completes at a wrong pose | Seeded from a wrong anchor, and the local search agreed | Add wr_where_am_i (its veto exists for this). Check what made the anchor wrong |
| Mission fails or stops on every recovery | It treats cancels as failure or `/initialpose` as an operator pose | See INTEGRATION.md section 6 |
| Docking restarts during recovery | `/dock_robot` not in `cancel_actions` | Add it |
| AMCL warns "Failed to transform initial pose in time" on a seed | The seed carries the latest odometry stamp; harmless while the robot is still | None needed |

## Tuning the main thresholds

| What | How to measure | Set |
|---|---|---|
| `max_localization_residual_m/rad` | Watchdog-free run: AMCL step minus odometry step at each AMCL update | Several times your p99, below the size of a jump you care about |
| `trusted_position_variance` | AMCL position variance while you know it is right | About its p90 |
| `imu_accel_residual_mps2` | `||a| − g|` while driving normally, over thresholds and rough floor | Above its p99, below real bumps |
| `heading_disagreement_rad` | Health `heading_disagreement_deg` over a long run | Well above its maximum on a clean run |
| `scan_fit_min_deficit` | `scan_fit_best_fraction − scan_fit_fraction` in `Shock verified` events (correct poses) | Above what correct poses show |

When you change a threshold, check it against several runs, not just the one that went
wrong.
