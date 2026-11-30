#!/usr/bin/env python3
# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Detect AMCL localization failures and coordinate a bounded recovery.

The watchdog watches AMCL, odometry, an optional gyro, optional IMU shock
sensors and the laser scan against the map. When localization looks wrong it
pauses navigation (cancels the configured actions), reseeds AMCL on
``/initialpose`` near the last trusted pose carried forward by odometry, asks
AMCL for stationary filter updates, and resumes only when the scan confirms
the new pose. It never triggers AMCL's global localization.

It can also act on ``wr_where_am_i`` (whole-map scan search): confident,
repeated "AMCL is in the wrong place" verdicts reseed AMCL at the guessed
pose, which solves the kidnapped-robot and start-anywhere cases.

The design, every trigger and every constant are explained in
docs/HOW_IT_WORKS.md. Dates in the comments (2026-10-22 ...) refer to
incidents recorded on the Titania robot, where this node was developed.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
from typing import Optional

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    qos_profile_action_status_default,
    qos_profile_sensor_data,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from wr_localization_watchdog.scan_map_fit import (
    EdgeMap,
    FitResult,
    local_fit,
    pose_is_displaced,
    scan_points,
)


GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True)
class Pose2D:
    """A planar pose: x, y (m) and yaw (rad)."""

    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Motion2D:
    """A planar motion expressed in the frame of its start pose."""

    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class SeedAnchor:
    """A map pose paired with the odometry poses observed at the same time."""

    frame_id: str
    map_pose: Pose2D
    wheel_odom: Optional[Pose2D]
    ekf_odom: Optional[Pose2D]
    gyro_yaw: Optional[float] = None
    gyro_epoch: int = -1


def _stamp_seconds(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9


def _yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def pose2d(pose: Pose) -> Pose2D:
    """Convert a geometry_msgs/Pose to a planar pose."""
    return Pose2D(pose.position.x, pose.position.y, _yaw(pose.orientation))


def relative_motion(start: Pose2D, end: Pose2D) -> Motion2D:
    """Return end relative to start, expressed in start's body frame."""
    dx = end.x - start.x
    dy = end.y - start.y
    cosine = math.cos(start.yaw)
    sine = math.sin(start.yaw)
    return Motion2D(
        cosine * dx + sine * dy,
        -sine * dx + cosine * dy,
        _wrap(end.yaw - start.yaw),
    )


def compose(base: Pose2D, motion: Motion2D) -> Pose2D:
    """Apply a body-frame relative motion to a pose."""
    cosine = math.cos(base.yaw)
    sine = math.sin(base.yaw)
    return Pose2D(
        base.x + cosine * motion.x - sine * motion.y,
        base.y + sine * motion.x + cosine * motion.y,
        _wrap(base.yaw + motion.yaw),
    )


def _nearest(history, stamp: float, tolerance: float) -> Optional[Pose2D]:
    best = None
    best_error = tolerance
    for sample_stamp, pose in history:
        error = abs(sample_stamp - stamp)
        if error <= best_error:
            best = pose
            best_error = error
    return best


def motion_residual(first: Motion2D, second: Motion2D) -> tuple[float, float]:
    """Compare two frame-independent relative motions."""
    translation = math.hypot(first.x - second.x, first.y - second.y)
    rotation = abs(_wrap(first.yaw - second.yaw))
    return translation, rotation


def acceleration_residual(acceleration) -> float:
    """Return magnitude above or below gravity, independent of sensor tilt."""
    magnitude = math.sqrt(
        acceleration.x * acceleration.x
        + acceleration.y * acceleration.y
        + acceleration.z * acceleration.z
    )
    return abs(magnitude - GRAVITY_MPS2)


def vertical_rate(acceleration, angular_velocity) -> Optional[float]:
    """Return the angular rate about measured gravity (up), any mounting.

    A stationary accelerometer reads the reaction to gravity, which points up,
    so the projection of the gyro vector onto it is the robot yaw rate
    regardless of how the IMU is rotated on the robot.
    """
    magnitude = math.sqrt(
        acceleration.x * acceleration.x
        + acceleration.y * acceleration.y
        + acceleration.z * acceleration.z
    )
    if magnitude < 0.5 * GRAVITY_MPS2:
        return None
    return (
        angular_velocity.x * acceleration.x
        + angular_velocity.y * acceleration.y
        + angular_velocity.z * acceleration.z
    ) / magnitude


def covariance_quality(msg: PoseWithCovarianceStamped) -> tuple[float, float]:
    """Return (larger of the x/y variances, yaw variance) of a pose message."""
    covariance = msg.pose.covariance
    position_variance = max(covariance[0], covariance[7])
    yaw_variance = covariance[35]
    return position_variance, yaw_variance


class LocalizationWatchdog(Node):
    """Pause navigation and reseed AMCL after a localization anomaly."""

    def __init__(self, **kwargs):
        """Declare parameters and wire topics; kwargs go to rclpy Node."""
        super().__init__('localization_watchdog', **kwargs)

        # Fused odometry (EKF output, or wheel odometry on robots without an
        # EKF). Every input below that is '' or [] is disabled.
        self.declare_parameter('odom_topic', '/odom')
        # Raw wheel odometry, independent of the EKF. Preferred for carrying
        # the last trusted pose forward, and compared with the gyro.
        self.declare_parameter('wheel_odom_topic', '')
        # Optional visual odometry; only reported in health and events.
        self.declare_parameter('visual_odom_topic', '')
        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        # IMUs watched for collision shocks.
        self.declare_parameter(
            'imu_topics', [],
            ParameterDescriptor(type=ParameterType.PARAMETER_STRING_ARRAY))
        self.declare_parameter(
            'nomotion_update_service', '/request_nomotion_update')
        # Every action that can move the base. While recovery is active, new
        # goals on any of them are cancelled again (the docking server, for
        # example, re-sends its staging goal after a cancel).
        self.declare_parameter(
            'cancel_actions',
            ['/navigate_to_pose', '/navigate_through_poses'])
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('base_frame', 'base_link')
        # Used only if TF cannot provide the scan frame's mount pose.
        self.declare_parameter('fallback_scan_x_m', 0.0)
        self.declare_parameter('fallback_scan_y_m', 0.0)
        self.declare_parameter('fallback_scan_yaw_rad', 0.0)
        # hardware_id of the DiagnosticStatus events.
        self.declare_parameter('hardware_id', 'robot')
        # Scan-to-map fit against occupied *edges* (see scan_map_fit). A pose
        # is displaced when a fit at least min_deficit better exists at least
        # min_offset away; on 2026-10-23 this flagged every displaced pose
        # and no correct one.
        self.declare_parameter('scan_fit_enabled', True)
        self.declare_parameter('scan_fit_tolerance_m', 0.10)
        self.declare_parameter('scan_fit_min_deficit', 0.15)
        self.declare_parameter('scan_fit_min_offset_m', 0.15)
        self.declare_parameter('scan_fit_window_m', 0.30)
        self.declare_parameter('scan_fit_monitor_period_s', 2.0)
        self.declare_parameter('scan_fit_monitor_trigger_count', 3)
        # A shock alone no longer resets AMCL; it starts a verification
        # window and recovery runs only if localization is actually bad.
        self.declare_parameter('shock_verify_delay_s', 1.0)
        self.declare_parameter('shock_verify_window_s', 4.0)
        self.declare_parameter('shock_verify_period_s', 0.5)
        self.declare_parameter('shock_trigger_count', 2)
        # Seeds are published only when the robot is still and level, or
        # after this long; a seed taken mid-bump on 2026-10-23 drifted 0.25 m.
        self.declare_parameter('seed_settle_timeout_s', 3.0)
        self.declare_parameter('level_tilt_rad', math.radians(4.0))
        self.declare_parameter('max_localization_residual_m', 0.40)
        self.declare_parameter(
            'max_localization_residual_rad', math.radians(20.0))
        self.declare_parameter('max_odom_step_m', 0.15)
        self.declare_parameter(
            'max_odom_step_rad', math.radians(20.0))
        self.declare_parameter('max_odom_speed_mps', 0.80)
        self.declare_parameter('max_odom_yaw_rate_rps', 2.5)
        self.declare_parameter('imu_accel_residual_mps2', 4.0)
        self.declare_parameter('imu_angular_speed_rps', 3.5)
        self.declare_parameter('imu_trigger_samples', 3)
        self.declare_parameter('imu_sample_gap_s', 0.10)
        self.declare_parameter('high_position_variance', 0.25)
        self.declare_parameter(
            'high_yaw_variance', math.radians(20.0) ** 2)
        self.declare_parameter('high_covariance_duration_s', 3.0)
        # On 2026-10-23 a correctly localized AMCL reported stddev 0.05 m
        # median, 0.12 m p90, 0.19 m p95. Anchors are motion-compensated, so
        # a recent moderate pose is better than an old tight one, but a pose
        # looser than 0.2 m must not become the reseed reference.
        self.declare_parameter('trusted_position_variance', 0.04)
        self.declare_parameter(
            'trusted_yaw_variance', math.radians(15.0) ** 2)
        # Must be tighter than the 0.30 m seed itself; the old 0.09 (0.30 m)
        # declared convergence on an unconverged cloud.
        self.declare_parameter('recovery_position_variance', 0.0225)
        self.declare_parameter(
            'recovery_yaw_variance', math.radians(15.0) ** 2)
        self.declare_parameter('recovery_stable_samples', 5)
        # A stationary robot tightens the AMCL cloud only ~0.03 m/s, and in a
        # cluttered room it may never reach recovery_position_variance
        # (2026-10-23 hobby room: stuck at 0.22-0.40 m with a correct mean).
        # Accept instead when the scan confirms the AMCL mean: the fit there
        # is about as good as anywhere nearby. The test is relative, so
        # clutter that lowers every candidate's score does not defeat it.
        self.declare_parameter('recovery_fit_period_s', 1.0)
        self.declare_parameter('recovery_fit_samples', 3)
        self.declare_parameter('recovery_fit_max_deficit', 0.08)
        self.declare_parameter('recovery_fit_min_fraction', 0.25)
        self.declare_parameter('recovery_fit_max_position_stddev_m', 0.35)
        self.declare_parameter(
            'recovery_fit_max_yaw_stddev_rad', math.radians(25.0))
        # The seed heading comes from the gyro; a converged mean far from it
        # is a symmetric-room alias (2026-10-23: AMCL settled 90 deg off).
        self.declare_parameter(
            'recovery_fit_max_seed_yaw_error_rad', math.radians(20.0))
        self.declare_parameter('recovery_minimum_s', 2.0)
        self.declare_parameter('local_recovery_timeout_s', 8.0)
        # Yaw source independent of the wheels. When an external force such as
        # the dock twists the robot, the wheels are commanded straight and
        # wheel odometry does not see the rotation; the gyro does.
        self.declare_parameter('heading_gyro_topic', '')
        self.declare_parameter(
            'heading_disagreement_rad', math.radians(30.0))
        self.declare_parameter('heading_disagreement_decay_s', 30.0)
        # A disagreement is not acted on while the scan fits AMCL's pose
        # well: on 2026-11-29 door-lip slip built up 23 deg, two docking
        # turns took it past 30 deg, and the recovery cancelled docking
        # with AMCL right (where_am_i agreed within 0.1 m and 3 deg).
        self.declare_parameter('heading_fit_min_fraction', 0.45)
        self.declare_parameter('heading_fit_max_dyaw_rad', math.radians(5.0))
        self.declare_parameter(
            'anchor_max_disagreement_rad', math.radians(10.0))
        self.declare_parameter('gyro_bias_time_constant_s', 20.0)
        self.declare_parameter('max_seed_attempts', 3)
        self.declare_parameter('stationary_linear_mps', 0.03)
        self.declare_parameter('stationary_angular_rps', 0.05)
        self.declare_parameter('seed_drift_fraction', 0.10)
        # Gyro heading error measured 1-3 % of the turned angle (2026-10-23
        # turn ratios 0.975-1.003), far below the wheel-based 10 %.
        self.declare_parameter('seed_gyro_yaw_drift_fraction', 0.03)
        self.declare_parameter('max_seed_xy_stddev_m', 1.0)
        self.declare_parameter(
            'max_seed_yaw_stddev_rad', math.radians(45.0))
        self.declare_parameter('nomotion_update_period_s', 0.5)
        self.declare_parameter('cancel_delay_s', 0.25)
        self.declare_parameter('initial_pose_xy_stddev_m', 0.30)
        self.declare_parameter(
            'initial_pose_yaw_stddev_rad', math.radians(15.0))
        # Global relocalization from where_am_i (whole-map scan search).
        # When it says AMCL is in the wrong place, confidently and the same
        # way on consecutive checks while the robot is still, recovery seeds
        # AMCL at its guess instead of the last trusted pose. On 2026-11-29
        # a start in the master-bedroom doorway left AMCL at the dock seed,
        # 9.2 m off, while where_am_i had the right pose (fit 0.88 vs 0.24).
        self.declare_parameter('global_seed_enabled', True)
        self.declare_parameter('global_seed_topic', '/where_am_i/status')
        self.declare_parameter('global_seed_min_fit', 0.60)
        self.declare_parameter('global_seed_min_margin', 0.10)
        self.declare_parameter('global_seed_count', 2)
        self.declare_parameter('global_seed_agree_m', 0.30)
        self.declare_parameter(
            'global_seed_agree_rad', math.radians(15.0))
        self.declare_parameter('global_seed_xy_stddev_m', 0.15)
        self.declare_parameter(
            'global_seed_yaw_stddev_rad', math.radians(5.0))
        self.declare_parameter('global_seed_cooldown_s', 30.0)
        # where_am_i veto (2026-11-29): the scan-fit check below only compares
        # poses within 0.3 m, so on both bringups that day recovery
        # "confirmed" the dock seed with the robot 9 m away (fit 0.37). While
        # a fresh confident amcl_suspect guess lies farther than this from
        # AMCL's pose, recovery does not finish and no trusted pose is taken.
        self.declare_parameter('where_am_i_veto_age_s', 25.0)
        self.declare_parameter('where_am_i_veto_distance_m', 0.5)
        # Mid-patrol check: a confident amcl_suspect while driving (or before
        # the second agreeing guess) pauses navigation, and where_am_i is asked
        # again every verify_period_s once the robot is still. 'agrees' or
        # verify_max_checks unconfirmed answers resume; two agreeing suspects
        # seed AMCL at the guess (the global seed above).
        self.declare_parameter('where_am_i_guess_service', '/where_am_i/guess')
        self.declare_parameter('verify_period_s', 2.0)
        self.declare_parameter('verify_max_checks', 3)
        self.declare_parameter('verify_timeout_s', 30.0)
        # A /where_am_i/guess call with no answer by then is given up (a
        # where_am_i restart must not leave the check waiting forever).
        self.declare_parameter('verify_request_timeout_s', 5.0)
        # After a check ends without a seed, a new one starts only after this
        # long: a guess that flips between two places must not pause the
        # patrol every 10 s. Two agreeing suspects with the robot still
        # still seed at once; an operator pick skips the wait.
        self.declare_parameter('verify_cooldown_s', 60.0)
        # After an operator's /initialpose, AMCL's jump is not an anomaly.
        self.declare_parameter('external_pose_grace_s', 3.0)

        self._max_localization_residual_m = self._parameter(
            'max_localization_residual_m')
        self._max_localization_residual_rad = self._parameter(
            'max_localization_residual_rad')
        self._max_odom_step_m = self._parameter('max_odom_step_m')
        self._max_odom_step_rad = self._parameter('max_odom_step_rad')
        self._max_odom_speed_mps = self._parameter('max_odom_speed_mps')
        self._max_odom_yaw_rate_rps = self._parameter(
            'max_odom_yaw_rate_rps')
        self._imu_accel_residual = self._parameter(
            'imu_accel_residual_mps2')
        self._imu_angular_speed = self._parameter(
            'imu_angular_speed_rps')
        self._imu_trigger_samples = int(self._parameter(
            'imu_trigger_samples'))
        self._imu_sample_gap_s = self._parameter('imu_sample_gap_s')
        self._high_position_variance = self._parameter(
            'high_position_variance')
        self._high_yaw_variance = self._parameter('high_yaw_variance')
        self._high_covariance_duration = self._parameter(
            'high_covariance_duration_s')
        self._trusted_position_variance = self._parameter(
            'trusted_position_variance')
        self._trusted_yaw_variance = self._parameter(
            'trusted_yaw_variance')
        self._recovery_position_variance = self._parameter(
            'recovery_position_variance')
        self._recovery_yaw_variance = self._parameter(
            'recovery_yaw_variance')
        self._recovery_stable_samples = int(self._parameter(
            'recovery_stable_samples'))
        self._recovery_minimum = self._parameter('recovery_minimum_s')
        self._recovery_fit_period = self._parameter('recovery_fit_period_s')
        self._recovery_fit_samples = max(1, int(self._parameter(
            'recovery_fit_samples')))
        self._recovery_fit_max_deficit = self._parameter(
            'recovery_fit_max_deficit')
        self._recovery_fit_min_fraction = self._parameter(
            'recovery_fit_min_fraction')
        self._recovery_fit_max_position_stddev = self._parameter(
            'recovery_fit_max_position_stddev_m')
        self._recovery_fit_max_yaw_stddev = self._parameter(
            'recovery_fit_max_yaw_stddev_rad')
        self._recovery_fit_max_seed_yaw_error = self._parameter(
            'recovery_fit_max_seed_yaw_error_rad')
        self._local_recovery_timeout = self._parameter(
            'local_recovery_timeout_s')
        self._heading_gyro_topic = self._parameter('heading_gyro_topic')
        self._heading_disagreement_limit = self._parameter(
            'heading_disagreement_rad')
        self._heading_disagreement_decay = self._parameter(
            'heading_disagreement_decay_s')
        self._heading_fit_min_fraction = self._parameter('heading_fit_min_fraction')
        self._heading_fit_max_dyaw = self._parameter('heading_fit_max_dyaw_rad')
        self._anchor_max_disagreement = self._parameter(
            'anchor_max_disagreement_rad')
        self._gyro_bias_tau = self._parameter('gyro_bias_time_constant_s')
        self._max_seed_attempts = max(
            1, int(self._parameter('max_seed_attempts')))
        self._stationary_linear = self._parameter('stationary_linear_mps')
        self._stationary_angular = self._parameter('stationary_angular_rps')
        self._seed_drift_fraction = self._parameter('seed_drift_fraction')
        self._seed_gyro_yaw_drift_fraction = self._parameter(
            'seed_gyro_yaw_drift_fraction')
        self._max_seed_xy_stddev = self._parameter('max_seed_xy_stddev_m')
        self._max_seed_yaw_stddev = self._parameter(
            'max_seed_yaw_stddev_rad')
        self._nomotion_update_period = self._parameter(
            'nomotion_update_period_s')
        self._cancel_delay = self._parameter('cancel_delay_s')
        self._initial_xy_stddev = self._parameter('initial_pose_xy_stddev_m')
        self._initial_yaw_stddev = self._parameter(
            'initial_pose_yaw_stddev_rad')
        self._global_min_fit = self._parameter('global_seed_min_fit')
        self._global_min_margin = self._parameter('global_seed_min_margin')
        self._global_count = max(1, int(self._parameter('global_seed_count')))
        self._global_agree_m = self._parameter('global_seed_agree_m')
        self._global_agree_rad = self._parameter('global_seed_agree_rad')
        self._global_xy_stddev = self._parameter('global_seed_xy_stddev_m')
        self._global_yaw_stddev = self._parameter(
            'global_seed_yaw_stddev_rad')
        self._global_cooldown = self._parameter('global_seed_cooldown_s')
        self._veto_age = self._parameter('where_am_i_veto_age_s')
        self._veto_distance = self._parameter('where_am_i_veto_distance_m')
        self._verify_period = self._parameter('verify_period_s')
        self._verify_max_checks = max(1, int(self._parameter('verify_max_checks')))
        self._verify_timeout = self._parameter('verify_timeout_s')
        self._verify_request_timeout = self._parameter('verify_request_timeout_s')
        self._verify_cooldown = self._parameter('verify_cooldown_s')
        self._external_grace = self._parameter('external_pose_grace_s')
        self._base_frame = self._parameter('base_frame')
        self._hardware_id = str(self._parameter('hardware_id'))
        self._imu_topics = [
            topic for topic in (self._parameter('imu_topics') or []) if topic]
        self._visual_odom_topic = self._parameter('visual_odom_topic')
        self._fallback_scan_mount = (
            self._parameter('fallback_scan_x_m'),
            self._parameter('fallback_scan_y_m'),
            self._parameter('fallback_scan_yaw_rad'))
        self._scan_fit_enabled = bool(self._parameter('scan_fit_enabled'))
        self._scan_fit_tolerance = self._parameter('scan_fit_tolerance_m')
        self._scan_fit_min_deficit = self._parameter('scan_fit_min_deficit')
        self._scan_fit_min_offset = self._parameter('scan_fit_min_offset_m')
        self._scan_fit_window = self._parameter('scan_fit_window_m')
        self._scan_fit_monitor_period = self._parameter(
            'scan_fit_monitor_period_s')
        self._scan_fit_monitor_count = max(1, int(self._parameter(
            'scan_fit_monitor_trigger_count')))
        self._shock_verify_delay = self._parameter('shock_verify_delay_s')
        self._shock_verify_window = self._parameter('shock_verify_window_s')
        self._shock_verify_period = self._parameter('shock_verify_period_s')
        self._shock_trigger_count = max(1, int(self._parameter(
            'shock_trigger_count')))
        self._seed_settle_timeout = self._parameter('seed_settle_timeout_s')
        self._level_tilt = self._parameter('level_tilt_rad')

        transient_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._active_pub = self.create_publisher(
            Bool, '/localization/recovery_active', transient_qos)
        self._request_pub = self.create_publisher(
            Bool, '/localization/relocalize_request', 10)
        self._collision_pub = self.create_publisher(
            DiagnosticArray, '/localization/collision_event', 10)
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, '/diagnostics', 10)
        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self._nomotion_client = self.create_client(
            Empty, self.get_parameter('nomotion_update_service').value)
        self._cancel_clients = {}
        self._last_cancel: dict[str, float] = {}
        for action in self.get_parameter('cancel_actions').value:
            self._cancel_clients[action] = self.create_client(
                CancelGoal, f'{action}/_action/cancel_goal')
            self.create_subscription(
                GoalStatusArray, f'{action}/_action/status',
                lambda msg, name=action: self._on_action_status(msg, name),
                qos_profile_action_status_default)

        self._latest_odom: Optional[Odometry] = None
        self._previous_odom: Optional[Odometry] = None
        self._previous_amcl: Optional[PoseWithCovarianceStamped] = None
        self._amcl_odom_snapshot: Optional[Pose2D] = None
        self._latest_amcl: Optional[PoseWithCovarianceStamped] = None
        self._latest_visual_odom: Optional[Odometry] = None
        self._anchor: Optional[SeedAnchor] = None
        self._latest_wheel_odom: Optional[Odometry] = None
        self._wheel_odom_received = -math.inf
        self._wheel_history: deque = deque(maxlen=100)
        self._ekf_history: deque = deque(maxlen=100)
        self._seed_attempts = 0
        self._gyro_yaw = 0.0
        self._gyro_bias = 0.0
        self._gyro_rate = 0.0
        self._gyro_epoch = 0
        self._gyro_stamp: Optional[float] = None
        self._gyro_received = -math.inf
        self._gyro_at_wheel: Optional[float] = None
        self._heading_disagreement = 0.0
        self._started = self._now()
        self._last_health_report = -math.inf
        self._odom_received = -math.inf
        self._amcl_received = -math.inf
        self._visual_odom_received = -math.inf
        self._imu_received: dict[str, float] = {}
        self._high_covariance_since: Optional[float] = None
        self._imu_streaks: dict[str, tuple[int, float]] = {}
        self._recovery_stage = 'idle'
        self._recovery_started = 0.0
        self._recovery_stage_started = 0.0
        self._recovery_stable_count = 0
        self._recovery_fit_count = 0
        self._last_recovery_fit_check = -math.inf
        self._last_seed: Optional[Pose2D] = None
        self._last_seed_time = -math.inf
        self._cancel_at: Optional[float] = None
        self._last_nomotion_request = -math.inf
        self._nomotion_request_in_flight = False
        self._timed_out_reported = False
        self._recovery_reason = ''
        self._seed_pending = False
        self._seed_requested = -math.inf
        self._pre_jump_odom: Optional[Pose2D] = None
        self._global_seed: Optional[Pose2D] = None
        self._global_guess: Optional[Pose2D] = None
        self._global_streak = 0
        self._last_global_seed_time = -math.inf
        self._wai_guess: Optional[Pose2D] = None
        self._wai_time = -math.inf
        self._verify_checks = 0
        self._last_verify_request = -math.inf
        # Send time of the open /where_am_i/guess call, None when none.
        self._verify_request_sent: Optional[float] = None
        self._last_verify_end = -math.inf
        self._own_seeds: deque = deque(maxlen=20)
        self._ignore_jumps_until = -math.inf
        self._gravity_fast: Optional[tuple[float, float, float]] = None
        self._gravity_level: Optional[tuple[float, float, float]] = None
        self._gravity_stamp: Optional[float] = None
        self._tilt = 0.0
        self._edge_map: Optional[EdgeMap] = None
        self._latest_scan: Optional[LaserScan] = None
        self._scan_received = -math.inf
        self._scan_mount: Optional[tuple[float, float, float]] = None
        self._last_fit: Optional[FitResult] = None
        self._last_fit_check = -math.inf
        self._fit_displaced_count = 0
        self._shock_since: Optional[float] = None
        self._shock_values: dict = {}
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value,
            self._on_odom, 20)
        if self._parameter('wheel_odom_topic'):
            self.create_subscription(
                Odometry, self._parameter('wheel_odom_topic'),
                self._on_wheel_odom, 20)
        if self._visual_odom_topic:
            self.create_subscription(
                Odometry, self._visual_odom_topic,
                self._on_visual_odom, 20)
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.get_parameter('amcl_pose_topic').value,
            self._on_amcl, 10)
        imu_topics = list(self._imu_topics)
        if (self._heading_gyro_topic
                and self._heading_gyro_topic not in imu_topics):
            imu_topics.append(self._heading_gyro_topic)
        for topic in imu_topics:
            self.create_subscription(
                Imu, topic,
                lambda msg, source=topic: self._on_imu(msg, source),
                50)
        if self._scan_fit_enabled:
            map_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(
                OccupancyGrid, self._parameter('map_topic'),
                self._on_map, map_qos)
            self.create_subscription(
                LaserScan, self._parameter('scan_topic'),
                self._on_scan, qos_profile_sensor_data)

        self._guess_client = self.create_client(
            Trigger, self._parameter('where_am_i_guess_service'))
        if self._parameter('global_seed_enabled'):
            self.create_subscription(
                String, self._parameter('global_seed_topic'),
                self._on_where_am_i, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose',
            self._on_initial_pose, 10)

        self.create_timer(0.2, self._on_timer)
        self._active_pub.publish(Bool(data=False))

    def _parameter(self, name: str):
        return self.get_parameter(name).value

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_visual_odom(self, msg: Odometry) -> None:
        self._latest_visual_odom = msg
        self._visual_odom_received = self._now()

    def _on_map(self, msg: OccupancyGrid) -> None:
        origin = msg.info.origin
        if abs(_yaw(origin.orientation)) > 1e-3:
            self.get_logger().error(
                'Rotated map origins are not supported; scan-fit checks '
                'disabled')
            self._edge_map = None
            return
        self._edge_map = EdgeMap.from_occupancy(
            msg.data, msg.info.width, msg.info.height, msg.info.resolution,
            origin.position.x, origin.position.y)
        self.get_logger().info(
            f'Scan-fit map ready ({msg.info.width}x{msg.info.height})')

    def _on_scan(self, msg: LaserScan) -> None:
        self._latest_scan = msg
        self._scan_received = self._now()

    def _scan_mount_pose(self, frame_id: str) -> tuple[float, float, float]:
        if self._scan_mount is not None:
            return self._scan_mount
        try:
            transform = self._tf_buffer.lookup_transform(
                self._base_frame, frame_id, Time())
        except TransformException:
            return self._fallback_scan_mount
        translation = transform.transform.translation
        self._scan_mount = (
            translation.x, translation.y,
            _yaw(transform.transform.rotation))
        return self._scan_mount

    def _scan_fit_ready(self) -> bool:
        return (self._scan_fit_enabled
                and self._edge_map is not None
                and self._latest_amcl is not None
                and self._now() - self._scan_received <= 0.5)

    def _current_map_pose(self) -> Optional[Pose2D]:
        """AMCL pose advanced by odometry to the present."""
        if self._latest_amcl is None:
            return None
        pose = pose2d(self._latest_amcl.pose.pose)
        if (self._amcl_odom_snapshot is not None
                and self._latest_odom is not None):
            pose = compose(pose, relative_motion(
                self._amcl_odom_snapshot,
                pose2d(self._latest_odom.pose.pose)))
        return pose

    def _fit_at(self, pose: Pose2D) -> Optional[FitResult]:
        scan = self._latest_scan
        if scan is None or self._edge_map is None:
            return None
        mount_x, mount_y, mount_yaw = self._scan_mount_pose(
            scan.header.frame_id)
        points = scan_points(
            scan.ranges, scan.angle_min, scan.angle_increment,
            mount_x, mount_y, mount_yaw,
            min_range=max(scan.range_min, 0.25),
            max_range=min(scan.range_max, 8.0))
        return local_fit(
            self._edge_map, points, pose.x, pose.y, pose.yaw,
            tolerance=self._scan_fit_tolerance,
            window_m=self._scan_fit_window)

    def _check_scan_fit(self, now: float) -> Optional[bool]:
        """Return True if displaced, False if consistent, None if unknown."""
        self._last_fit_check = now
        if not self._scan_fit_ready():
            return None
        pose = self._current_map_pose()
        result = self._fit_at(pose) if pose is not None else None
        self._last_fit = result
        if result is None:
            return None
        displaced = pose_is_displaced(
            result, self._scan_fit_min_deficit, self._scan_fit_min_offset)
        self._fit_displaced_count = (
            self._fit_displaced_count + 1 if displaced else 0)
        return displaced

    def _fit_values(self) -> dict:
        result = self._last_fit
        if result is None:
            return {}
        return {
            'scan_fit_fraction': result.fraction,
            'scan_fit_best_fraction': result.best_fraction,
            'scan_fit_best_offset_m': result.best_offset_m,
            'scan_fit_best_dyaw_rad': result.best_dyaw,
        }

    def _update_tilt(self, msg: Imu) -> None:
        """Track tilt from level using the accelerometer's gravity vector."""
        acceleration = msg.linear_acceleration
        magnitude = math.sqrt(
            acceleration.x * acceleration.x
            + acceleration.y * acceleration.y
            + acceleration.z * acceleration.z)
        if magnitude < 0.5 * GRAVITY_MPS2:
            return
        unit = (acceleration.x / magnitude, acceleration.y / magnitude,
                acceleration.z / magnitude)
        stamp = _stamp_seconds(msg)
        dt = 0.0 if self._gravity_stamp is None else stamp - self._gravity_stamp
        self._gravity_stamp = stamp
        if self._gravity_fast is None or not 0.0 < dt <= 0.5:
            self._gravity_fast = unit
        else:
            alpha = min(1.0, dt / 0.2)
            self._gravity_fast = tuple(
                fast + (new - fast) * alpha
                for fast, new in zip(self._gravity_fast, unit))
        reference = self._still_reference()
        settled = (
            abs(magnitude - GRAVITY_MPS2) < 0.5
            and reference is not None
            and abs(reference.twist.twist.linear.x) < 0.01
            and abs(reference.twist.twist.angular.z) < 0.01)
        if self._gravity_level is None:
            if settled:
                self._gravity_level = unit
        elif settled and 0.0 < dt <= 0.5:
            # Slow reference: a brief stop on a threshold barely moves it.
            alpha = min(1.0, dt / 60.0)
            self._gravity_level = tuple(
                level + (new - level) * alpha
                for level, new in zip(self._gravity_level, unit))
        if self._gravity_level is None:
            self._tilt = 0.0
            return
        dot = sum(a * b for a, b in zip(self._gravity_fast,
                                        self._gravity_level))
        norm = math.sqrt(sum(a * a for a in self._gravity_fast)) * math.sqrt(
            sum(b * b for b in self._gravity_level))
        self._tilt = math.acos(max(-1.0, min(1.0, dot / max(norm, 1e-9))))

    def _still_reference(self) -> Optional[Odometry]:
        """Odometry used to tell whether the wheels are still.

        Wheel odometry when it is configured and fresh; otherwise the fused
        odometry (robots that publish wheel odometry only on odom_topic).
        """
        if (self._latest_wheel_odom is not None
                and self._now() - self._wheel_odom_received <= 0.5):
            return self._latest_wheel_odom
        return self._latest_odom

    def _is_level(self) -> bool:
        return (not self._gyro_fresh()
                or self._tilt <= self._level_tilt)

    def _on_wheel_odom(self, msg: Odometry) -> None:
        now = self._now()
        previous = self._latest_wheel_odom
        self._wheel_odom_received = now
        self._latest_wheel_odom = msg
        self._wheel_history.append(
            (_stamp_seconds(msg), pose2d(msg.pose.pose)))
        if not self._gyro_fresh():
            self._gyro_at_wheel = None
            self._heading_disagreement = 0.0
            return
        if previous is None or self._gyro_at_wheel is None:
            self._gyro_at_wheel = self._gyro_yaw
            return
        dt = _stamp_seconds(msg) - _stamp_seconds(previous)
        if not 0.0 < dt <= 1.0:
            self._gyro_at_wheel = self._gyro_yaw
            return
        wheel_yaw = _wrap(
            pose2d(msg.pose.pose).yaw - pose2d(previous.pose.pose).yaw)
        gyro_yaw = self._gyro_yaw - self._gyro_at_wheel
        self._gyro_at_wheel = self._gyro_yaw
        decay = math.exp(-dt / max(self._heading_disagreement_decay, 1e-3))
        self._heading_disagreement = (
            self._heading_disagreement * decay + (gyro_yaw - wheel_yaw))
        if abs(self._heading_disagreement) >= self._heading_disagreement_limit:
            values = {'disagreement_rad': self._heading_disagreement}
            if self._recovery_stage == 'idle' and self._scan_fits_amcl():
                values.update(self._fit_values())
                self.get_logger().info(
                    f'gyro/wheel heading disagreement '
                    f'{math.degrees(self._heading_disagreement):.0f} deg, but the scan '
                    "fits AMCL's pose; not relocalizing")
                self._publish_event(
                    DiagnosticStatus.OK, 'Heading disagreement dismissed',
                    "scan fits AMCL's pose", values)
                self._heading_disagreement = 0.0
                return
            self._trigger_recovery('gyro/wheel heading disagreement', values)

    def _scan_fits_amcl(self) -> bool:
        """Strong evidence that AMCL's pose, heading included, is right."""
        if not self._scan_fit_ready() or self._where_am_i_veto():
            return False
        pose = self._current_map_pose()
        result = self._fit_at(pose) if pose is not None else None
        self._last_fit = result
        return (result is not None
                and result.fraction >= self._heading_fit_min_fraction
                and result.deficit <= self._recovery_fit_max_deficit
                and abs(result.best_dyaw) <= self._heading_fit_max_dyaw)

    def _gyro_fresh(self) -> bool:
        return self._now() - self._gyro_received <= 0.25

    def _integrate_gyro(self, msg: Imu) -> None:
        rate = vertical_rate(msg.linear_acceleration, msg.angular_velocity)
        stamp = _stamp_seconds(msg)
        if rate is None:
            return
        previous = self._gyro_stamp
        self._gyro_stamp = stamp
        self._gyro_received = self._now()
        if previous is None or not 0.0 < stamp - previous <= 0.1:
            self._gyro_epoch += 1
            return
        dt = stamp - previous
        reference = self._still_reference()
        wheels_still = (
            reference is not None
            and abs(reference.twist.twist.angular.z) < 0.01
            and abs(reference.twist.twist.linear.x) < 0.01
        )
        if wheels_still and abs(rate - self._gyro_bias) < 0.05:
            self._gyro_bias += (rate - self._gyro_bias) * min(
                1.0, dt / max(self._gyro_bias_tau, 1e-3))
        self._gyro_rate = rate - self._gyro_bias
        self._gyro_yaw += self._gyro_rate * dt

    def _on_odom(self, msg: Odometry) -> None:
        self._odom_received = self._now()
        previous = self._latest_odom
        self._previous_odom = previous
        self._latest_odom = msg
        self._ekf_history.append(
            (_stamp_seconds(msg), pose2d(msg.pose.pose)))
        if previous is None:
            return
        dt = _stamp_seconds(msg) - _stamp_seconds(previous)
        if not 0.001 <= dt <= 1.0:
            return
        motion = relative_motion(
            pose2d(previous.pose.pose), pose2d(msg.pose.pose))
        distance = math.hypot(motion.x, motion.y)
        distance_limit = max(
            self._max_odom_step_m, self._max_odom_speed_mps * dt + 0.05)
        yaw_limit = max(
            self._max_odom_step_rad,
            self._max_odom_yaw_rate_rps * dt + math.radians(3.0))
        if distance > distance_limit or abs(motion.yaw) > yaw_limit:
            self._trigger_recovery(
                'odometry discontinuity',
                {
                    'distance_m': distance,
                    'yaw_rad': abs(motion.yaw),
                    'sample_period_s': dt,
                },
            )

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self._amcl_received = self._now()
        previous_amcl = self._previous_amcl
        previous_odom = self._amcl_odom_snapshot
        current_odom = (
            pose2d(self._latest_odom.pose.pose)
            if self._latest_odom is not None else None
        )
        self._latest_amcl = msg
        self._previous_amcl = msg
        self._amcl_odom_snapshot = current_odom

        consistent = True
        if (previous_amcl is not None and previous_odom is not None
                and current_odom is not None
                and self._now() >= self._ignore_jumps_until):
            amcl_delta = relative_motion(
                pose2d(previous_amcl.pose.pose), pose2d(msg.pose.pose))
            odom_delta = relative_motion(previous_odom, current_odom)
            translation, rotation = motion_residual(amcl_delta, odom_delta)
            consistent = (
                translation <= self._max_localization_residual_m
                and rotation <= self._max_localization_residual_rad
            )
            if not consistent:
                self._trigger_recovery(
                    'AMCL pose discontinuity',
                    {
                        'translation_residual_m': translation,
                        'yaw_residual_rad': rotation,
                    },
                )

        position_variance, yaw_variance = covariance_quality(msg)
        if (consistent and self._recovery_stage == 'idle'
                and self._shock_since is None
                and self._fit_displaced_count == 0
                and abs(self._heading_disagreement)
                <= self._anchor_max_disagreement
                and position_variance <= self._trusted_position_variance
                and yaw_variance <= self._trusted_yaw_variance
                and not self._where_am_i_veto()):
            self._update_anchor(msg)

        if self._recovery_stage != 'idle':
            if (consistent
                    and position_variance <= self._recovery_position_variance
                    and yaw_variance <= self._recovery_yaw_variance):
                self._recovery_stable_count += 1
            else:
                self._recovery_stable_count = 0

    def _on_imu(self, msg: Imu, source: str) -> None:
        self._imu_received[source] = self._now()
        if self._heading_gyro_topic and source == self._heading_gyro_topic:
            self._integrate_gyro(msg)
            self._update_tilt(msg)
        accel_residual = acceleration_residual(msg.linear_acceleration)
        angular_speed = math.sqrt(
            msg.angular_velocity.x * msg.angular_velocity.x
            + msg.angular_velocity.y * msg.angular_velocity.y
            + msg.angular_velocity.z * msg.angular_velocity.z
        )
        now = self._now()
        count, previous_time = self._imu_streaks.get(source, (0, -math.inf))
        above_threshold = (
            accel_residual >= self._imu_accel_residual
            or angular_speed >= self._imu_angular_speed
        )
        if above_threshold:
            if now - previous_time <= self._imu_sample_gap_s:
                count += 1
            else:
                count = 1
            self._imu_streaks[source] = (count, now)
            if count == self._imu_trigger_samples:
                values = {
                    'source': source,
                    'acceleration_residual_mps2': accel_residual,
                    'angular_speed_rps': angular_speed,
                    'accel_x': msg.linear_acceleration.x,
                    'accel_y': msg.linear_acceleration.y,
                    'accel_z': msg.linear_acceleration.z,
                }
                self._publish_event(
                    DiagnosticStatus.WARN, 'Potential collision',
                    'confirmed IMU shock', values, collision=True)
                if self._anchor is None:
                    self.get_logger().warning(
                        'IMU shock detected before a trusted AMCL pose was '
                        'available; event logged without resetting AMCL')
                elif (self._recovery_stage == 'idle'
                        and self._shock_since is None):
                    # Many bumps leave AMCL intact; verify before resetting.
                    self._shock_since = now
                    self._shock_values = values
                    self._fit_displaced_count = 0
                    self.get_logger().info(
                        'IMU shock; verifying localization before deciding '
                        'whether to recover')
        else:
            self._imu_streaks[source] = (0, now)

    def _update_anchor(self, msg: PoseWithCovarianceStamped) -> None:
        stamp = _stamp_seconds(msg)
        wheel = _nearest(self._wheel_history, stamp, 0.25)
        if wheel is None and self._latest_wheel_odom is not None:
            wheel = pose2d(self._latest_wheel_odom.pose.pose)
        ekf = _nearest(self._ekf_history, stamp, 0.25)
        if ekf is None and self._latest_odom is not None:
            ekf = pose2d(self._latest_odom.pose.pose)
        gyro = self._gyro_yaw if self._gyro_fresh() else None
        self._anchor = SeedAnchor(
            msg.header.frame_id or 'map', pose2d(msg.pose.pose), wheel, ekf,
            gyro, self._gyro_epoch)

    def _seed_pose(
            self, use_pre_jump_odom: bool
    ) -> Optional[tuple[Pose2D, Motion2D, str]]:
        """Propagate the anchor map pose by odometry motion since the anchor.

        Wheel odometry is preferred for translation because it is
        independent of EKF behavior. EKF odometry is the fallback; after an
        EKF discontinuity the sample before the jump is used. Yaw comes from
        the gyro when available, because an external twist (for example the
        dock catching the robot) rotates the robot without rotating the
        wheels differentially.
        """
        if self._global_seed is not None:
            # The robot was still when where_am_i made the guess.
            return self._global_seed, Motion2D(0.0, 0.0, 0.0), 'where_am_i'
        anchor = self._anchor
        if anchor is None:
            return None
        if (anchor.wheel_odom is not None
                and self._latest_wheel_odom is not None):
            motion = relative_motion(
                anchor.wheel_odom,
                pose2d(self._latest_wheel_odom.pose.pose))
            source = 'wheel_odom'
        elif anchor.ekf_odom is not None and self._latest_odom is not None:
            reference = pose2d(self._latest_odom.pose.pose)
            if use_pre_jump_odom and self._pre_jump_odom is not None:
                reference = self._pre_jump_odom
            motion = relative_motion(anchor.ekf_odom, reference)
            source = 'odom'
        else:
            motion = Motion2D(0.0, 0.0, 0.0)
            source = 'none'
        # The last integral remains the best yaw estimate if the stream
        # paused; a gap that restarted integration changes the epoch.
        if (anchor.gyro_yaw is not None
                and anchor.gyro_epoch == self._gyro_epoch):
            motion = Motion2D(
                motion.x, motion.y,
                _wrap(self._gyro_yaw - anchor.gyro_yaw))
            source += '+gyro_yaw'
        return compose(anchor.map_pose, motion), motion, source

    def _publish_seed(self, reason: str) -> bool:
        result = self._seed_pose(reason == 'odometry discontinuity')
        if result is None:
            return False
        pose, motion, source = result
        refined = ''
        if self._scan_fit_ready():
            fit = self._fit_at(pose)
            # Only a clear improvement moves the seed; the seed covariance
            # still spans the propagated pose either way.
            if fit is not None and fit.deficit >= 0.10:
                pose = Pose2D(pose.x + fit.best_dx, pose.y + fit.best_dy,
                              _wrap(pose.yaw + fit.best_dyaw))
                refined = (f' refined by scan fit ({fit.fraction:.2f}->'
                           f'{fit.best_fraction:.2f}, '
                           f'{fit.best_offset_m:.2f} m)')
        widen = float(self._seed_attempts)
        travel = math.hypot(motion.x, motion.y)
        if source == 'where_am_i':
            # A whole-map guess with nothing to propagate: tight, widened
            # only by reseeds.
            xy_stddev = min(self._max_seed_xy_stddev,
                            self._global_xy_stddev * (1.0 + 0.5 * widen))
            yaw_stddev = min(self._max_seed_yaw_stddev,
                             self._global_yaw_stddev * (1.0 + 0.5 * widen))
        else:
            xy_stddev = min(
                self._max_seed_xy_stddev,
                self._initial_xy_stddev * (1.0 + 0.5 * widen)
                + self._seed_drift_fraction * travel)
            if source.endswith('+gyro_yaw'):
                # Reseeding cannot improve a gyro heading, and a wide yaw lets
                # the cloud settle on a rotated alias of a rectangular room.
                yaw_stddev = min(
                    self._max_seed_yaw_stddev,
                    self._initial_yaw_stddev
                    + self._seed_gyro_yaw_drift_fraction * abs(motion.yaw))
            else:
                yaw_stddev = min(
                    self._max_seed_yaw_stddev,
                    self._initial_yaw_stddev * (1.0 + 0.5 * widen)
                    + self._seed_drift_fraction * (abs(motion.yaw) + travel))

        seed = PoseWithCovarianceStamped()
        seed.header.stamp = (
            self._latest_odom.header.stamp
            if self._latest_odom is not None
            else self.get_clock().now().to_msg()
        )
        seed.header.frame_id = (
            self._anchor.frame_id if self._anchor is not None else 'map')
        seed.pose.pose.position.x = pose.x
        seed.pose.pose.position.y = pose.y
        seed.pose.pose.orientation.z = math.sin(pose.yaw / 2.0)
        seed.pose.pose.orientation.w = math.cos(pose.yaw / 2.0)
        seed.pose.covariance = [0.0] * 36
        seed.pose.covariance[0] = xy_stddev ** 2
        seed.pose.covariance[7] = xy_stddev ** 2
        seed.pose.covariance[35] = yaw_stddev ** 2
        self._own_seeds.append((pose.x, pose.y))
        self._initial_pose_pub.publish(seed)
        self._seed_attempts += 1
        self._last_seed = pose
        self._last_seed_time = self._now()
        self._recovery_fit_count = 0
        self.get_logger().warning(
            f'Published bounded AMCL seed {self._seed_attempts}/'
            f'{self._max_seed_attempts} at ({pose.x:.2f}, {pose.y:.2f}, '
            f'{math.degrees(pose.yaw):.0f} deg) propagated by {source} '
            f'({travel:.2f} m, {math.degrees(motion.yaw):.0f} deg){refined}; '
            f'stddev {xy_stddev:.2f} m, {math.degrees(yaw_stddev):.0f} deg')
        self._publish_event(
            DiagnosticStatus.WARN, 'Localization seed published', reason, {
                'seed_x': pose.x,
                'seed_y': pose.y,
                'seed_yaw': pose.yaw,
                'propagation_source': source + (
                    '+scan_fit' if refined else ''),
                'propagated_distance_m': travel,
                'propagated_yaw_rad': motion.yaw,
                'xy_stddev_m': xy_stddev,
                'yaw_stddev_rad': yaw_stddev,
                'attempt': self._seed_attempts,
            })
        return True

    def _is_stationary(self) -> bool:
        now = self._now()
        if (self._gyro_fresh()
                and abs(self._gyro_rate) > self._stationary_angular):
            return False
        sources = [self._latest_odom]
        if now - self._wheel_odom_received <= 0.5:
            sources.append(self._latest_wheel_odom)
        for msg in sources:
            if msg is None:
                continue
            twist = msg.twist.twist
            if (math.hypot(twist.linear.x, twist.linear.y)
                    > self._stationary_linear
                    or abs(twist.angular.z) > self._stationary_angular):
                return False
        return True

    def _trigger_recovery(self, reason: str, values: dict) -> None:
        now = self._now()
        if self._recovery_stage != 'idle':
            return

        self._recovery_stage = 'local'
        self._recovery_started = now
        self._recovery_stage_started = now
        self._recovery_stable_count = 0
        self._recovery_fit_count = 0
        self._last_recovery_fit_check = -math.inf
        self._last_seed = None
        self._last_seed_time = -math.inf
        self._recovery_reason = reason
        self._seed_attempts = 0
        self._shock_since = None
        self._cancel_at = now + self._cancel_delay
        self._timed_out_reported = False
        self._pre_jump_odom = (
            pose2d(self._previous_odom.pose.pose)
            if self._previous_odom is not None else None)
        self._active_pub.publish(Bool(data=True))
        self._request_pub.publish(Bool(data=True))
        self.get_logger().warning(f'Starting localization recovery: {reason}')
        self._publish_event(
            DiagnosticStatus.WARN, 'Localization recovery started',
            reason, values)

        if self._anchor is None and self._global_seed is None:
            self.get_logger().warning(
                'No trusted pose is available; keeping the current AMCL '
                'particle cloud and requesting stationary scan updates')
            return
        self._seed_pending = True
        self._seed_requested = now
        self._try_seed(now)

    def _try_seed(self, now: float) -> None:
        """Seed only when still and level; a mid-bump seed poisons AMCL."""
        settled = self._is_stationary() and self._is_level()
        waited = now - self._seed_requested
        if not settled and waited < self._seed_settle_timeout:
            return
        if not settled:
            self.get_logger().warning(
                f'Robot not settled after {waited:.1f} s '
                f'(tilt {math.degrees(self._tilt):.1f} deg); seeding anyway')
        self._seed_pending = False
        self._recovery_stage_started = now
        self._recovery_stable_count = 0
        self._publish_seed(self._recovery_reason)

    def _on_timer(self) -> None:
        now = self._now()
        if now - self._last_health_report >= 1.0:
            self._last_health_report = now
            self._publish_health(now)
        self._check_covariance(now)
        if self._recovery_stage == 'idle':
            self._check_localization(now)
            return

        if self._cancel_at is not None and now >= self._cancel_at:
            self._cancel_at = None
            self._cancel_navigation()

        self._request_nomotion_update(now)

        if self._recovery_stage == 'verify':
            self._verify_step(now)
            return

        if self._seed_pending:
            self._try_seed(now)
            return

        if (now - self._recovery_started >= self._recovery_minimum
                and self._recovery_stable_count
                >= self._recovery_stable_samples
                and self._is_stationary()):
            if self._where_am_i_veto():
                self._recovery_stable_count = 0
                self._log_veto()
            elif self._check_scan_fit(now):
                # AMCL is confident but the scan disagrees with the map
                # here: the cloud converged on a wrong pose.
                self._recovery_stable_count = 0
                self.get_logger().warning(
                    'AMCL converged but the scan fits the map better '
                    f'{self._last_fit.best_offset_m:.2f} m away; not '
                    'accepting the pose')
            else:
                self._finish_recovery()
                return
        if self._fit_confirms_recovery(now):
            self._finish_recovery('scan fit confirmed the AMCL pose')
            return

        stage_age = now - self._recovery_stage_started
        if (self._recovery_stage != 'local'
                or stage_age < self._local_recovery_timeout
                or self._recovery_fit_count > 0):
            # A confirmation streak in progress beats a wider reseed.
            return
        if ((self._anchor is not None or self._global_seed is not None)
                and self._seed_attempts < self._max_seed_attempts):
            self._recovery_stage_started = now
            self._recovery_stable_count = 0
            self.get_logger().warning(
                'Bounded recovery has not converged; reseeding with a wider '
                'bounded covariance')
            self._seed_pending = True
            self._seed_requested = now
            self._try_seed(now)
            return
        self._recovery_stage = 'failed'
        if not self._timed_out_reported:
            self._timed_out_reported = True
            self.get_logger().error(
                'Localization recovery did not converge; navigation remains '
                'paused until AMCL converges or an operator sets the pose')
            self._publish_event(
                DiagnosticStatus.ERROR, 'Localization recovery failed',
                'AMCL did not converge within bounded recovery',
                {'seed_attempts': self._seed_attempts})

    def _fit_confirms_recovery(self, now: float) -> bool:
        """Accept a loose AMCL cloud whose mean the scan fit confirms."""
        if (now - self._recovery_started < self._recovery_minimum
                or now - self._last_recovery_fit_check
                < self._recovery_fit_period):
            return False
        self._last_recovery_fit_check = now
        ok = self._recovery_fit_ok()
        self._recovery_fit_count = self._recovery_fit_count + 1 if ok else 0
        return self._recovery_fit_count >= self._recovery_fit_samples

    def _recovery_fit_ok(self) -> bool:
        if self._where_am_i_veto():
            self._log_veto()
            return False
        if (self._seed_pending or not self._is_stationary()
                or not self._scan_fit_ready()
                or self._amcl_received <= self._last_seed_time):
            return False
        position_variance, yaw_variance = covariance_quality(
            self._latest_amcl)
        if (position_variance
                > self._recovery_fit_max_position_stddev ** 2
                or yaw_variance > self._recovery_fit_max_yaw_stddev ** 2):
            return False
        pose = self._current_map_pose()
        if pose is None:
            return False
        if (self._last_seed is not None
                and abs(_wrap(pose.yaw - self._last_seed.yaw))
                > self._recovery_fit_max_seed_yaw_error):
            return False
        result = self._fit_at(pose)
        self._last_fit = result
        return (result is not None
                and result.fraction >= self._recovery_fit_min_fraction
                and result.deficit <= self._recovery_fit_max_deficit)

    def _check_localization(self, now: float) -> None:
        """While idle: verify after shocks and monitor scan/map agreement."""
        shock_age = (None if self._shock_since is None
                     else now - self._shock_since)
        if shock_age is not None and not self._scan_fit_ready():
            # Cannot verify without a map and scan; keep the old behavior.
            values = self._shock_values
            self._shock_since = None
            self._trigger_recovery('confirmed IMU shock', values)
            return
        if shock_age is not None and shock_age < self._shock_verify_delay:
            return
        period = (self._shock_verify_period if shock_age is not None
                  else self._scan_fit_monitor_period)
        if now - self._last_fit_check < period:
            return
        displaced = self._check_scan_fit(now)
        if shock_age is not None:
            values = dict(self._shock_values)
            values.update(self._fit_values())
            position_variance, _ = covariance_quality(self._latest_amcl)
            if (self._fit_displaced_count >= self._shock_trigger_count
                    or (shock_age >= self._shock_verify_window
                        and self._fit_displaced_count > 0)):
                self._trigger_recovery(
                    'IMU shock followed by scan/map mismatch', values)
            elif position_variance >= self._high_position_variance:
                values['position_variance'] = position_variance
                self._trigger_recovery(
                    'IMU shock followed by poor AMCL covariance', values)
            elif shock_age >= self._shock_verify_window:
                self._shock_since = None
                self.get_logger().info(
                    'IMU shock verified: localization still consistent')
                self._publish_event(
                    DiagnosticStatus.OK, 'Shock verified',
                    'localization consistent after shock', values)
            return
        if displaced and (self._fit_displaced_count
                          >= self._scan_fit_monitor_count):
            self._trigger_recovery(
                'sustained scan/map mismatch', self._fit_values())

    def _check_covariance(self, now: float) -> None:
        if self._latest_amcl is None or self._recovery_stage != 'idle':
            self._high_covariance_since = None
            return
        position_variance, yaw_variance = covariance_quality(
            self._latest_amcl)
        high = (
            position_variance >= self._high_position_variance
            or yaw_variance >= self._high_yaw_variance
        )
        if not high:
            self._high_covariance_since = None
            return
        if self._high_covariance_since is None:
            self._high_covariance_since = now
        elif (
            now - self._high_covariance_since
            >= self._high_covariance_duration
        ):
            self._trigger_recovery(
                'sustained poor AMCL covariance',
                {
                    'position_variance': position_variance,
                    'yaw_variance': yaw_variance,
                    'duration_s': now - self._high_covariance_since,
                },
            )

    def _request_nomotion_update(self, now: float) -> None:
        if self._nomotion_request_in_flight:
            return
        if now - self._last_nomotion_request < self._nomotion_update_period:
            return
        if not self._nomotion_client.service_is_ready():
            return
        self._last_nomotion_request = now
        self._nomotion_request_in_flight = True
        future = self._nomotion_client.call_async(Empty.Request())
        future.add_done_callback(self._nomotion_response)

    def _nomotion_response(self, future) -> None:
        self._nomotion_request_in_flight = False
        exception = future.exception()
        if exception is not None:
            self.get_logger().error(
                f'AMCL no-motion update call failed: {exception}')

    def _cancel_navigation(self) -> None:
        for action in self._cancel_clients:
            self._cancel_action(action)

    def _cancel_action(self, action: str) -> None:
        client = self._cancel_clients[action]
        self._last_cancel[action] = self._now()
        if not client.service_is_ready():
            return
        # A zero goal id and stamp cancels every goal on the server.
        future = client.call_async(CancelGoal.Request())
        future.add_done_callback(
            lambda done, name=action: self._cancel_response(done, name))

    def _cancel_response(self, future, action: str) -> None:
        exception = future.exception()
        if exception is not None:
            self.get_logger().error(
                f'{action} goal cancellation failed: {exception}')
            return
        if future.result().goals_canceling:
            self.get_logger().warning(
                f'Canceled {action} goals while localization recovers')

    def _on_action_status(self, msg: GoalStatusArray, action: str) -> None:
        """Re-cancel goals that start while recovery is active."""
        if self._recovery_stage == 'idle' or self._cancel_at is not None:
            return
        active = any(
            status.status in (GoalStatus.STATUS_ACCEPTED,
                              GoalStatus.STATUS_EXECUTING)
            for status in msg.status_list)
        if active and self._now() - self._last_cancel.get(
                action, -math.inf) >= 1.0:
            self.get_logger().warning(
                f'New {action} goal during localization recovery; '
                'cancelling it')
            self._cancel_action(action)

    def _on_where_am_i(self, msg: String) -> None:
        """Act on where_am_i: veto, verify, or a global relocalization."""
        verdict = None
        operator = False
        try:
            status = json.loads(msg.data)
            verdict = status.get('verdict')
            operator = bool(status.get('operator_pick'))
            confident = (verdict == 'amcl_suspect'
                         and (operator
                              or (float(status['fit']) >= self._global_min_fit
                                  and float(status['margin']) >= self._global_min_margin)))
            guess = Pose2D(float(status['x']), float(status['y']),
                           math.radians(float(status['yaw_deg'])))
        except (ValueError, KeyError, TypeError, AttributeError):
            confident = False
        now = self._now()
        self._wai_guess = guess if confident else None
        self._wai_time = now
        if self._recovery_stage == 'verify' and not confident:
            self._verify_answer(verdict)
        if not confident:
            self._global_guess = None
            self._global_streak = 0
            return
        previous = self._global_guess
        same = (previous is not None
                and math.hypot(guess.x - previous.x, guess.y - previous.y)
                <= self._global_agree_m
                and abs(_wrap(guess.yaw - previous.yaw))
                <= self._global_agree_rad)
        self._global_streak = self._global_streak + 1 if same else 1
        self._global_guess = guess
        # An operator's pick (answer to a where_am_i question) needs no streak.
        needed = 1 if operator else self._global_count
        values = {
            'guess_x': guess.x, 'guess_y': guess.y, 'guess_yaw': guess.yaw,
            'room': str(status.get('room')), 'fit': float(status['fit']),
            'margin': float(status['margin']),
            'amcl_fit': status.get('amcl_fit'),
            'amcl_distance_m': status.get('amcl_distance_m'),
            'operator_pick': operator,
        }
        stationary = self._is_stationary()
        if self._recovery_stage == 'idle' and (self._global_streak < needed or not stationary):
            # Stop and look again rather than wait 10 s (or drive on lost).
            if operator or now - self._last_verify_end >= self._verify_cooldown:
                self._start_verify(values)
            return
        if (self._global_streak < needed
                or (not operator and now - self._last_global_seed_time < self._global_cooldown)
                or not stationary
                or (not operator and self._recovery_stage == 'local'
                    and self._global_seed is not None)):
            return
        self._start_global_seed(guess, values)

    def _where_am_i_veto(self) -> bool:
        """True while a fresh confident where_am_i guess is far from AMCL."""
        if (self._wai_guess is None or self._latest_amcl is None
                or self._now() - self._wai_time > self._veto_age):
            return False
        pose = pose2d(self._latest_amcl.pose.pose)
        return (math.hypot(pose.x - self._wai_guess.x, pose.y - self._wai_guess.y)
                > self._veto_distance)

    def _log_veto(self) -> None:
        guess = self._wai_guess
        self.get_logger().warning(
            f'where_am_i places the robot at ({guess.x:.2f}, {guess.y:.2f}), away from '
            'AMCL; not accepting the AMCL pose', throttle_duration_sec=5.0)

    def _start_verify(self, values: dict) -> None:
        """Pause navigation and ask where_am_i again once the robot is still."""
        now = self._now()
        self._recovery_stage = 'verify'
        self._recovery_started = now
        self._recovery_stage_started = now
        self._recovery_stable_count = 0
        self._recovery_fit_count = 0
        self._recovery_reason = 'where_am_i: AMCL may be in the wrong place'
        self._seed_attempts = 0
        self._last_seed = None
        self._last_seed_time = -math.inf
        self._shock_since = None
        self._seed_pending = False
        self._cancel_at = now + self._cancel_delay
        self._timed_out_reported = False
        self._verify_checks = 0
        self._last_verify_request = now
        self._verify_request_sent = None
        self._active_pub.publish(Bool(data=True))
        self.get_logger().warning(
            'where_am_i suspects AMCL; pausing navigation to check again '
            f"(guess {values['room']} ({values['guess_x']:.2f}, {values['guess_y']:.2f}), "
            f"fit {values['fit']:.2f} vs AMCL {values['amcl_fit']})")
        self._publish_event(
            DiagnosticStatus.WARN, 'Localization check started', self._recovery_reason, values)

    def _verify_step(self, now: float) -> None:
        if now - self._recovery_started >= self._verify_timeout:
            self._finish_recovery('where_am_i check timed out; resuming')
            return
        sent = self._verify_request_sent
        if sent is not None and now - sent < self._verify_request_timeout:
            return
        if sent is not None:
            self.get_logger().warning('where_am_i did not answer the check; asking again')
            self._verify_request_sent = None
        if (not self._is_stationary()
                or now - self._last_verify_request < self._verify_period):
            return
        if not self._guess_client.service_is_ready():
            self._finish_recovery('where_am_i unavailable; resuming')
            return
        self._last_verify_request = now
        self._verify_request_sent = now

        def done(_future, sent=now):
            # An answer to an older, abandoned call leaves the new one open.
            if self._verify_request_sent == sent:
                self._verify_request_sent = None
        # The answer also arrives on /where_am_i/status (_on_where_am_i).
        self._guess_client.call_async(Trigger.Request()).add_done_callback(done)

    def _verify_answer(self, verdict: Optional[str]) -> None:
        if verdict == 'agrees':
            self._finish_recovery('where_am_i agrees after a stop')
            return
        self._verify_checks += 1
        if self._verify_checks >= self._verify_max_checks:
            self._finish_recovery(
                f'where_am_i did not confirm its guess ({verdict}); resuming')

    def _start_global_seed(self, guess: Pose2D, values: dict) -> None:
        now = self._now()
        reason = 'where_am_i: AMCL is in the wrong place'
        self._global_seed = guess
        self._global_streak = 0
        self._last_global_seed_time = now
        # The old anchor is part of the wrong belief.
        self._anchor = None
        if self._recovery_stage == 'idle':
            self._trigger_recovery(reason, values)
            return
        # Already recovering (e.g. from a dock seed that is itself wrong):
        # restart the local stage from the global guess.
        self._recovery_stage = 'local'
        self._recovery_reason = reason
        self._recovery_stage_started = now
        self._recovery_stable_count = 0
        self._recovery_fit_count = 0
        self._seed_attempts = 0
        self._timed_out_reported = False
        self._active_pub.publish(Bool(data=True))
        self.get_logger().warning(f'Restarting localization recovery: {reason}')
        self._publish_event(
            DiagnosticStatus.WARN, 'Localization recovery restarted', reason, values)
        self._seed_pending = True
        self._seed_requested = now
        self._try_seed(now)

    def _on_initial_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """An operator's pose (not one of our seeds) is authoritative."""
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if any(abs(x - ox) < 1e-6 and abs(y - oy) < 1e-6
               for ox, oy in self._own_seeds):
            return
        self._anchor = None
        self._global_seed = None
        # Guesses from before the operator's pose must not count towards a
        # reseed away from it.
        self._global_guess = None
        self._global_streak = 0
        self._wai_guess = None
        self._previous_amcl = None
        self._amcl_odom_snapshot = None
        self._fit_displaced_count = 0
        self._shock_since = None
        self._ignore_jumps_until = self._now() + self._external_grace
        self.get_logger().info(
            f'External /initialpose at ({x:.2f}, {y:.2f}); trusting it')
        if self._recovery_stage != 'idle':
            self._seed_pending = False
            self._finish_recovery('operator set the pose')

    def _finish_recovery(self, how: str = 'AMCL covariance converged'
                         ) -> None:
        duration = self._now() - self._recovery_started
        stage = self._recovery_stage
        self._recovery_stage = 'idle'
        if stage == 'verify':
            self._last_verify_end = self._now()
        self._verify_request_sent = None
        self._global_seed = None
        self._recovery_stable_count = 0
        self._recovery_fit_count = 0
        self._high_covariance_since = None
        self._fit_displaced_count = 0
        self._shock_since = None
        # The reseed accounted for any twist the wheels missed.
        self._heading_disagreement = 0.0
        self._active_pub.publish(Bool(data=False))
        self.get_logger().info(
            f'Localization recovery converged in {duration:.1f} s '
            f'({stage} stage): {how}')
        values = {'duration_s': duration}
        values.update(self._fit_values())
        self._publish_event(
            DiagnosticStatus.OK, 'Localization recovery complete',
            f'{stage} recovery converged: {how}', values)

    def _publish_health(self, now: float) -> None:
        def age(received: float) -> float:
            return math.inf if not math.isfinite(received) else now - received

        odom_age = age(self._odom_received)
        amcl_age = age(self._amcl_received)
        visual_age = age(self._visual_odom_received)
        imu_ages = {
            topic: age(self._imu_received.get(topic, -math.inf))
            for topic in self._imu_topics
        }
        level = DiagnosticStatus.OK
        message = 'localization inputs healthy'
        if self._recovery_stage != 'idle':
            level = DiagnosticStatus.WARN
            message = f'{self._recovery_stage} recovery active'
        elif now - self._started >= 5.0 and (
                odom_age > 1.0 or amcl_age > 2.0):
            level = DiagnosticStatus.ERROR
            message = 'required localization input is stale'
        elif now - self._started >= 5.0 and (
                (self._visual_odom_topic and visual_age > 2.0)
                or any(value > 2.0 for value in imu_ages.values())):
            level = DiagnosticStatus.WARN
            message = 'optional localization evidence (IMU, visual odometry) is stale'

        values = {
            'recovery_stage': self._recovery_stage,
            'heading_disagreement_deg': math.degrees(
                self._heading_disagreement),
            'gyro_bias_deg_s': math.degrees(self._gyro_bias),
            'heading_gyro_fresh': self._gyro_fresh(),
            'odom_age_s': odom_age,
            'amcl_age_s': amcl_age,
            'visual_odom_age_s': visual_age,
        }
        values.update({
            f'{topic}_age_s': value for topic, value in imu_ages.items()
        })
        self._publish_event(level, 'Health', message, values)

    def _publish_event(
            self, level: int, name: str, message: str, values: dict,
            collision: bool = False) -> None:
        status = DiagnosticStatus()
        status.level = level
        status.name = f'localization_watchdog: {name}'
        status.message = message
        status.hardware_id = self._hardware_id
        event_values = dict(values)
        if self._latest_amcl is not None:
            pose = self._latest_amcl.pose.pose
            event_values.update({
                'map_x': pose.position.x,
                'map_y': pose.position.y,
                'map_yaw': _yaw(pose.orientation),
            })
        if self._latest_visual_odom is not None:
            visual = self._latest_visual_odom.pose.pose
            event_values.update({
                'visual_odom_x': visual.position.x,
                'visual_odom_y': visual.position.y,
            })
        status.values = [
            KeyValue(key=str(key), value=str(value))
            for key, value in sorted(event_values.items())
        ]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self._diagnostics_pub.publish(array)
        if collision:
            self._collision_pub.publish(array)


def main(args=None):
    """Run the localization_watchdog node."""
    rclpy.init(args=args)
    node = LocalizationWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
