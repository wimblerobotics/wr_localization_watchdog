# Changelog

## 1.0.0 (2026-11-30)

First release, extracted from the Titania robot (`wimblerobotics/titania` at `ec915ba`,
`titania_bringup/localization_watchdog.py` and `scan_map_fit.py`).

Changes from the Titania version:

- Package `wr_localization_watchdog`; the node is `localization_watchdog`.
- Robot-specific defaults removed. `wheel_odom_topic`, `heading_gyro_topic`,
  `imu_topics` and `visual_odom_topic` default to disabled; the scan fallback mount
  is zero; `cancel_actions` no longer includes `/dock_robot`.
- Without wheel odometry, stillness for gyro-bias learning and the level reference
  comes from `odom_topic`.
- New parameter `hardware_id`. Diagnostics keys `mighty_vio_*` renamed
  `visual_odom_*`.
- A shipped config listing every parameter, a launch file, and documentation.
