# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for frame-independent localization watchdog heuristics."""

import dataclasses
import json
import math
from pathlib import Path
import sys

from geometry_msgs.msg import (
    Pose,
    PoseWithCovarianceStamped,
    Quaternion,
    Vector3,
)
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.context import Context
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_msgs.msg import String


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wr_localization_watchdog import localization_watchdog as WATCHDOG  # noqa: E402

# A full configuration: fused odometry, separate wheel odometry, a heading
# gyro and two shock IMUs (the topic names are only labels in these tests).
GYRO_TOPIC = '/imu/data'
TEST_PARAMETERS = [
    Parameter('wheel_odom_topic', value='/wheel_odom'),
    Parameter('heading_gyro_topic', value=GYRO_TOPIC),
    Parameter('imu_topics', value=[GYRO_TOPIC, '/camera/imu']),
]

GRAVITY_MPS2 = WATCHDOG.GRAVITY_MPS2
Pose2D = WATCHDOG.Pose2D
acceleration_residual = WATCHDOG.acceleration_residual
covariance_quality = WATCHDOG.covariance_quality
motion_residual = WATCHDOG.motion_residual
pose2d = WATCHDOG.pose2d
relative_motion = WATCHDOG.relative_motion
LocalizationWatchdog = WATCHDOG.LocalizationWatchdog


def _pose(x: float, y: float, yaw: float) -> Pose:
    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.orientation = Quaternion(
        x=0.0,
        y=0.0,
        z=math.sin(yaw / 2.0),
        w=math.cos(yaw / 2.0),
    )
    return pose


def _odom(
        x: float, y: float, yaw: float, stamp: float,
        w: float = 0.0) -> Odometry:
    msg = Odometry()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
    msg.pose.pose = _pose(x, y, yaw)
    msg.twist.twist.angular.z = w
    return msg


def _amcl(x: float, y: float, yaw: float, stamp: float,
          variance: float = 0.01) -> PoseWithCovarianceStamped:
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
    msg.pose.pose = _pose(x, y, yaw)
    msg.pose.covariance = [0.0] * 36
    msg.pose.covariance[0] = variance
    msg.pose.covariance[7] = variance
    msg.pose.covariance[35] = 0.01
    return msg


class _Recorder:

    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


@pytest.fixture
def clocked(watchdog):
    """Watchdog with a controllable clock and captured publishers."""
    now = [100.0]
    watchdog._now = lambda: now[0]
    watchdog._initial_pose_pub = _Recorder()
    watchdog._active_pub = _Recorder()
    watchdog._cancel_navigation = lambda: None
    watchdog._request_nomotion_update = lambda _now: None
    return watchdog, now


@pytest.fixture
def watchdog():
    context = Context()
    rclpy.init(context=context)
    node = LocalizationWatchdog(context=context, parameter_overrides=TEST_PARAMETERS)
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_relative_motion_ignores_unrelated_map_and_odom_origins():
    map_start = Pose2D(8.0, -3.0, 1.2)
    map_end = Pose2D(
        map_start.x + math.cos(map_start.yaw) * 0.25,
        map_start.y + math.sin(map_start.yaw) * 0.25,
        map_start.yaw + 0.1,
    )
    odom_start = Pose2D(-2.0, 7.0, -0.4)
    odom_end = Pose2D(
        odom_start.x + math.cos(odom_start.yaw) * 0.25,
        odom_start.y + math.sin(odom_start.yaw) * 0.25,
        odom_start.yaw + 0.1,
    )

    translation, rotation = motion_residual(
        relative_motion(map_start, map_end),
        relative_motion(odom_start, odom_end),
    )

    assert translation == pytest.approx(0.0, abs=1e-9)
    assert rotation == pytest.approx(0.0, abs=1e-9)


def test_motion_residual_detects_amcl_jump_not_present_in_odom():
    amcl = relative_motion(
        Pose2D(8.0, 2.0, 0.0), Pose2D(10.0, 4.0, 1.0))
    odom = relative_motion(
        Pose2D(0.0, 0.0, 0.0), Pose2D(0.1, 0.0, 0.02))

    translation, rotation = motion_residual(amcl, odom)

    assert translation > 2.0
    assert rotation > 0.9


def test_pose2d_extracts_wrapped_yaw():
    result = pose2d(_pose(1.0, 2.0, -2.8))

    assert result.x == 1.0
    assert result.y == 2.0
    assert result.yaw == pytest.approx(-2.8)


def test_gravity_alone_is_not_a_collision():
    assert acceleration_residual(
        Vector3(x=0.0, y=0.0, z=GRAVITY_MPS2)) == pytest.approx(0.0)
    tilted_gravity = GRAVITY_MPS2 / math.sqrt(3.0)
    assert acceleration_residual(Vector3(
        x=tilted_gravity, y=tilted_gravity, z=tilted_gravity,
    )) == pytest.approx(0.0)


def test_dynamic_acceleration_above_gravity_is_detected():
    residual = acceleration_residual(
        Vector3(x=8.0, y=0.0, z=GRAVITY_MPS2))

    assert residual > 2.5


def test_covariance_quality_uses_position_and_yaw_variances():
    msg = PoseWithCovarianceStamped()
    msg.pose.covariance = [0.0] * 36
    msg.pose.covariance[0] = 0.04
    msg.pose.covariance[7] = 0.09
    msg.pose.covariance[35] = 0.12

    assert covariance_quality(msg) == pytest.approx((0.09, 0.12))


def test_callbacks_ignore_normal_motion_with_large_map_odom_offset(watchdog):
    triggers = []
    watchdog._trigger_recovery = lambda reason, values: triggers.append(
        (reason, values))

    first_odom = _odom(0.0, 0.0, -0.4, 1.0)
    watchdog._on_odom(first_odom)
    first_amcl = PoseWithCovarianceStamped()
    first_amcl.pose.pose = _pose(8.0, -3.0, 1.2)
    watchdog._on_amcl(first_amcl)

    second_odom = _odom(
        0.1 * math.cos(-0.4), 0.1 * math.sin(-0.4), -0.35, 1.1)
    watchdog._on_odom(second_odom)
    second_amcl = PoseWithCovarianceStamped()
    second_amcl.pose.pose = _pose(
        8.0 + 0.1 * math.cos(1.2),
        -3.0 + 0.1 * math.sin(1.2),
        1.25,
    )
    watchdog._on_amcl(second_amcl)

    assert triggers == []


def test_callbacks_compensate_gravity_and_require_confirmed_shock(watchdog):
    triggers = []
    watchdog._trigger_recovery = lambda reason, values: triggers.append(
        (reason, values))
    watchdog._anchor = WATCHDOG.SeedAnchor(
        'map', Pose2D(0.0, 0.0, 0.0), None, None)

    gravity = Imu()
    gravity.linear_acceleration.z = GRAVITY_MPS2
    for _ in range(10):
        watchdog._on_imu(gravity, GYRO_TOPIC)
    assert triggers == []

    shock = Imu()
    shock.linear_acceleration.x = 12.0
    shock.linear_acceleration.z = GRAVITY_MPS2
    watchdog._on_imu(shock, GYRO_TOPIC)
    watchdog._on_imu(shock, GYRO_TOPIC)
    assert triggers == []
    watchdog._on_imu(shock, GYRO_TOPIC)

    # A shock starts verification rather than resetting AMCL.
    assert triggers == []
    assert watchdog._shock_since is not None

    # Without a map and scan to verify against, fall back to recovering.
    watchdog._on_timer()
    assert len(triggers) == 1
    assert triggers[0][0] == 'confirmed IMU shock'


def test_compose_inverts_relative_motion():
    start = Pose2D(8.3, 2.46, 0.0)
    end = Pose2D(8.1, 2.9, 1.5)

    result = WATCHDOG.compose(start, relative_motion(start, end))

    assert result.x == pytest.approx(end.x)
    assert result.y == pytest.approx(end.y)
    assert result.yaw == pytest.approx(end.yaw)


def test_seed_is_propagated_by_wheel_odometry_since_trusted_pose(clocked):
    """Reproduce the dock departure: the robot turned ~87 deg after AMCL."""
    watchdog, _ = clocked
    watchdog._on_wheel_odom(_odom(5.0, -1.0, 0.3, 1.0))
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(8.30, 2.46, 0.0, 1.0))

    turned = 0.3 + math.radians(87.0)
    watchdog._on_wheel_odom(_odom(5.0, -1.0, turned, 2.0))
    watchdog._on_odom(_odom(0.0, 0.0, math.radians(20.0), 2.0))
    watchdog._trigger_recovery('confirmed IMU shock', {})

    seed = watchdog._initial_pose_pub.messages[-1]
    assert seed.header.frame_id == 'map'
    assert seed.pose.pose.position.x == pytest.approx(8.30)
    assert seed.pose.pose.position.y == pytest.approx(2.46)
    assert WATCHDOG._yaw(seed.pose.pose.orientation) == pytest.approx(
        math.radians(87.0))
    assert seed.pose.covariance[35] > math.radians(15.0) ** 2


def test_discontinuity_without_wheel_odom_uses_pre_jump_odom(clocked):
    watchdog, _ = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(8.30, 2.46, 0.0, 1.0))
    watchdog._on_odom(_odom(0.0, 0.0, 0.5, 1.5))

    watchdog._on_odom(_odom(0.0, 0.0, 2.5, 1.55))

    assert watchdog._recovery_stage == 'local'
    seed = watchdog._initial_pose_pub.messages[-1]
    assert WATCHDOG._yaw(seed.pose.pose.orientation) == pytest.approx(0.5)


def test_timeout_reseeds_with_bounded_covariance_then_fails_closed(clocked):
    watchdog, now = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(8.30, 2.46, 0.0, 1.0))
    watchdog._trigger_recovery('sustained poor AMCL covariance', {})

    for _ in range(10):
        now[0] += watchdog._local_recovery_timeout + 0.1
        watchdog._on_timer()

    seeds = watchdog._initial_pose_pub.messages
    assert len(seeds) == watchdog._max_seed_attempts
    assert seeds[-1].pose.covariance[0] > seeds[0].pose.covariance[0]
    assert seeds[-1].pose.covariance[0] <= (
        watchdog._max_seed_xy_stddev ** 2 + 1e-9)
    assert watchdog._recovery_stage == 'failed'
    assert not hasattr(watchdog, '_global_client')
    assert watchdog._active_pub.messages[-1].data is True


def test_recovery_without_trusted_pose_never_escalates(clocked):
    watchdog, now = clocked
    watchdog._trigger_recovery('sustained poor AMCL covariance', {})
    now[0] += watchdog._local_recovery_timeout + 0.1
    watchdog._on_timer()

    assert watchdog._initial_pose_pub.messages == []
    assert watchdog._recovery_stage == 'failed'


def test_recovery_waits_until_robot_is_stationary(clocked):
    watchdog, now = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(8.30, 2.46, 0.0, 1.0))
    watchdog._trigger_recovery('confirmed IMU shock', {})
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.1, w=0.85))
    watchdog._recovery_stable_count = watchdog._recovery_stable_samples
    now[0] += watchdog._recovery_minimum + 0.1

    watchdog._on_timer()
    assert watchdog._recovery_stage == 'local'

    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.2))
    watchdog._on_timer()
    assert watchdog._recovery_stage == 'idle'
    assert watchdog._active_pub.messages[-1].data is False


def _imu(stamp: float, yaw_rate: float) -> Imu:
    """IMU mounted sideways: gravity on +y, so yaw rate is about +y."""
    msg = Imu()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
    msg.linear_acceleration.y = GRAVITY_MPS2
    msg.angular_velocity.y = yaw_rate
    return msg


def test_vertical_rate_is_independent_of_imu_mounting():
    up_z = WATCHDOG.vertical_rate(
        Vector3(x=0.0, y=0.0, z=GRAVITY_MPS2), Vector3(x=0.3, y=0.2, z=0.5))
    up_y = WATCHDOG.vertical_rate(
        Vector3(x=0.0, y=GRAVITY_MPS2, z=0.0), Vector3(x=0.3, y=0.5, z=0.2))
    assert up_z == pytest.approx(0.5)
    assert up_y == pytest.approx(0.5)
    assert WATCHDOG.vertical_rate(Vector3(), Vector3(z=1.0)) is None


def _drive_dock_twist(watchdog, now, wheel_yaw_rate):
    """Undock straight on the wheels while the dock twists the robot 90 deg."""
    gyro = watchdog._heading_gyro_topic
    stamp = 1.0
    watchdog._on_wheel_odom(_odom(0.0, 0.0, 0.0, stamp))
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, stamp))
    watchdog._on_imu(_imu(stamp, 0.0), gyro)
    watchdog._on_imu(_imu(stamp + 0.005, 0.0), gyro)
    watchdog._on_amcl(_amcl(8.30, 2.46, 0.0, stamp))
    assert watchdog._anchor.gyro_yaw is not None

    twist_rate = math.radians(90.0) / 3.0
    wheel_yaw = 0.0
    x = 0.0
    step = 0.005
    for i in range(1, 601):
        stamp = 1.005 + i * step
        now[0] += step
        watchdog._on_imu(_imu(stamp, twist_rate), gyro)
        if i % 10 == 0:
            x += 0.0003
            wheel_yaw += wheel_yaw_rate * 0.05
            watchdog._on_wheel_odom(_odom(
                x, 0.0, wheel_yaw, stamp, w=wheel_yaw_rate))
            watchdog._on_odom(_odom(x, 0.0, wheel_yaw, stamp))
    return stamp


def test_dock_twist_unseen_by_wheels_is_reseeded_from_gyro(clocked):
    watchdog, now = clocked
    _drive_dock_twist(watchdog, now, wheel_yaw_rate=0.0)

    # Triggered at ~30 deg of disagreement, but the robot was still being
    # twisted, so the seed waits.
    assert watchdog._recovery_stage == 'local'
    assert watchdog._initial_pose_pub.messages == []

    stamp = watchdog._gyro_stamp
    for _ in range(3):
        stamp += 0.005
        watchdog._on_imu(_imu(stamp, 0.0), watchdog._heading_gyro_topic)
    watchdog._on_timer()
    seed = watchdog._initial_pose_pub.messages[0]
    # The single seed carries the full gyro heading, not the wheels' 0 deg.
    assert math.degrees(WATCHDOG._yaw(seed.pose.pose.orientation)) == (
        pytest.approx(90.0, abs=3.0))


def test_commanded_turn_seen_by_wheels_and_gyro_does_not_trigger(clocked):
    watchdog, now = clocked
    _drive_dock_twist(
        watchdog, now, wheel_yaw_rate=math.radians(90.0) / 3.0)

    assert watchdog._recovery_stage == 'idle'
    assert abs(watchdog._heading_disagreement) < math.radians(3.0)


def test_gyro_bias_is_learned_while_wheels_are_still(clocked):
    watchdog, now = clocked
    gyro = watchdog._heading_gyro_topic
    bias = math.radians(0.5)
    watchdog._on_wheel_odom(_odom(0.0, 0.0, 0.0, 1.0))
    for i in range(20000):
        now[0] += 0.005
        watchdog._on_imu(_imu(1.0 + i * 0.005, bias), gyro)
        if i % 10 == 0:
            watchdog._on_wheel_odom(_odom(0.0, 0.0, 0.0, 1.0 + i * 0.005))

    assert watchdog._gyro_bias == pytest.approx(bias, rel=0.05)
    assert watchdog._recovery_stage == 'idle'


def _fit(fraction: float, best: float, dx: float = 0.0, dy: float = 0.0):
    return FitResult(fraction, best, dx, dy, 0.0, 180)


FitResult = WATCHDOG.FitResult


@pytest.fixture
def verifying(clocked):
    """Watchdog with a trusted anchor and a stubbed scan-fit source."""
    watchdog, now = clocked
    triggers = []
    watchdog._trigger_recovery = lambda reason, values: triggers.append(
        reason)
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(4.85, 9.50, -1.5, 1.0))
    watchdog._scan_fit_ready = lambda: True
    fits = [_fit(0.55, 0.58)]
    watchdog._fit_at = lambda pose: fits[0]
    return watchdog, now, triggers, fits


def _start_shock(watchdog):
    shock = Imu()
    shock.linear_acceleration.x = 12.0
    shock.linear_acceleration.z = GRAVITY_MPS2
    for _ in range(3):
        watchdog._on_imu(shock, '/camera/imu')
    assert watchdog._shock_since is not None


def test_shock_with_consistent_scan_fit_does_not_relocalize(verifying):
    watchdog, now, triggers, _ = verifying
    _start_shock(watchdog)
    for _ in range(12):
        now[0] += 0.5
        watchdog._on_timer()
    assert triggers == []
    assert watchdog._shock_since is None


def test_shock_with_displaced_scan_fit_relocalizes(verifying):
    """2026-10-23 threshold: AMCL slid 0.25 m into a solid map block."""
    watchdog, now, triggers, fits = verifying
    _start_shock(watchdog)
    fits[0] = _fit(0.19, 0.56, dx=-0.24, dy=-0.05)
    for _ in range(6):
        now[0] += 0.5
        watchdog._on_timer()
    assert triggers[0] == 'IMU shock followed by scan/map mismatch'


def test_yaw_only_fit_improvement_is_not_displacement(verifying):
    watchdog, now, triggers, fits = verifying
    fits[0] = FitResult(0.50, 0.78, 0.05, 0.0, math.radians(6.0), 180)
    for _ in range(20):
        now[0] += watchdog._scan_fit_monitor_period
        watchdog._on_timer()
    assert triggers == []


def test_sustained_scan_mismatch_triggers_recovery_without_shock(verifying):
    watchdog, now, triggers, fits = verifying
    fits[0] = _fit(0.18, 0.72, dx=0.30, dy=0.30)
    for _ in range(watchdog._scan_fit_monitor_count):
        now[0] += watchdog._scan_fit_monitor_period
        watchdog._on_timer()
    assert triggers == ['sustained scan/map mismatch']


def test_displaced_fit_blocks_anchor_updates(verifying):
    watchdog, now, _, fits = verifying
    anchor = watchdog._anchor
    fits[0] = _fit(0.18, 0.72, dx=0.30)
    now[0] += watchdog._scan_fit_monitor_period
    watchdog._on_timer()
    watchdog._on_odom(_odom(0.1, 0.0, 0.0, 2.0))
    watchdog._on_amcl(_amcl(4.95, 9.50, -1.5, 2.0))
    assert watchdog._anchor is anchor


def test_loose_amcl_pose_does_not_become_anchor(clocked):
    watchdog, _ = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(5.09, 9.33, -1.4, 1.0, variance=0.09))
    assert watchdog._anchor is None


def test_convergence_rejected_when_scan_disagrees(clocked):
    watchdog, now = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(4.85, 9.50, -1.5, 1.0))
    watchdog._trigger_recovery('test', {})
    watchdog._scan_fit_ready = lambda: True
    fits = [_fit(0.20, 0.58, dx=-0.25)]
    watchdog._fit_at = lambda pose: fits[0]
    now[0] += watchdog._recovery_minimum + 0.1
    watchdog._recovery_stable_count = watchdog._recovery_stable_samples
    watchdog._on_timer()
    assert watchdog._recovery_stage == 'local'

    fits[0] = _fit(0.55, 0.58)
    watchdog._recovery_stable_count = watchdog._recovery_stable_samples
    watchdog._on_timer()
    assert watchdog._recovery_stage == 'idle'


def test_loose_cloud_is_not_converged(clocked):
    watchdog, _ = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(4.85, 9.50, -1.5, 1.0))
    watchdog._trigger_recovery('test', {})
    for i in range(10):
        watchdog._on_amcl(_amcl(4.85, 9.50, -1.5, 1.1 + i * 0.1,
                                variance=0.23 ** 2))
    assert watchdog._recovery_stable_count == 0


def _loose_recovery(clocked, fit, amcl_yaw=-1.5, steps=6):
    """Stationary recovery with a loose cloud, as in a cluttered room."""
    watchdog, now = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(4.85, 9.50, -1.5, 1.0))
    watchdog._scan_fit_ready = lambda: True
    watchdog._fit_at = lambda pose: fit
    watchdog._trigger_recovery('sustained scan/map mismatch', {})
    assert watchdog._last_seed is not None
    for i in range(steps):
        now[0] += 1.0
        watchdog._on_amcl(_amcl(4.85, 9.50, amcl_yaw, 2.0 + i,
                                variance=0.27 ** 2))
        watchdog._on_timer()
        if watchdog._recovery_stage == 'idle':
            break
    return watchdog


def test_loose_cloud_confirmed_by_scan_fit_converges(clocked):
    """2026-10-23 hobby room: mean right, stddev stuck near 0.27 m."""
    watchdog = _loose_recovery(clocked, _fit(0.39, 0.40))
    assert watchdog._recovery_stable_count == 0
    assert watchdog._recovery_stage == 'idle'
    assert watchdog._active_pub.messages[-1].data is False


def test_rotated_alias_is_not_confirmed(clocked):
    """A cloud 90 deg off the gyro-based seed must not be accepted."""
    watchdog = _loose_recovery(
        clocked, _fit(0.39, 0.40), amcl_yaw=-1.5 + math.pi / 2)
    assert watchdog._recovery_stage != 'idle'


def test_displaced_fit_is_not_confirmed(clocked):
    watchdog = _loose_recovery(clocked, _fit(0.20, 0.42, dx=-0.20))
    assert watchdog._recovery_stage != 'idle'


def test_featureless_scan_is_not_confirmed(clocked):
    watchdog = _loose_recovery(clocked, _fit(0.10, 0.12))
    assert watchdog._recovery_stage != 'idle'


def test_gyro_seed_yaw_stays_tight_across_reseeds(clocked):
    """2026-10-23: a 96 deg gyro turn widened the seed to 30-45 deg."""
    watchdog, now = clocked
    watchdog._on_wheel_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(4.0, 9.0, 0.0, 1.0))
    watchdog._anchor = dataclasses.replace(
        watchdog._anchor, gyro_yaw=0.0, gyro_epoch=watchdog._gyro_epoch)
    watchdog._gyro_yaw = math.radians(-96.0)
    watchdog._trigger_recovery('sustained scan/map mismatch', {})
    for _ in range(3):
        now[0] += watchdog._local_recovery_timeout + 0.1
        watchdog._on_timer()
    seeds = watchdog._initial_pose_pub.messages
    assert len(seeds) == watchdog._max_seed_attempts
    yaw_stddevs = [math.degrees(math.sqrt(s.pose.covariance[35]))
                   for s in seeds]
    assert yaw_stddevs[0] == pytest.approx(15.0 + 0.03 * 96.0, abs=0.1)
    assert yaw_stddevs[-1] == pytest.approx(yaw_stddevs[0])
    assert seeds[-1].pose.covariance[0] > seeds[0].pose.covariance[0]


def _tilted_imu(stamp: float, tilt_rad: float) -> Imu:
    msg = Imu()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
    msg.linear_acceleration.x = GRAVITY_MPS2 * math.sin(tilt_rad)
    msg.linear_acceleration.z = GRAVITY_MPS2 * math.cos(tilt_rad)
    return msg


def test_seed_waits_while_robot_is_tilted_on_a_threshold(clocked):
    watchdog, now = clocked
    gyro = watchdog._heading_gyro_topic
    watchdog._on_wheel_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    stamp = 1.0
    for _ in range(20):
        stamp += 0.01
        watchdog._on_imu(_tilted_imu(stamp, 0.0), gyro)
    watchdog._on_amcl(_amcl(4.85, 9.50, -1.5, 1.0))
    for _ in range(100):
        stamp += 0.01
        now[0] += 0.01
        watchdog._on_imu(_tilted_imu(stamp, math.radians(9.0)), gyro)

    watchdog._trigger_recovery('test', {})
    assert watchdog._initial_pose_pub.messages == []
    for _ in range(100):
        stamp += 0.01
        now[0] += 0.01
        watchdog._on_imu(_tilted_imu(stamp, math.radians(9.0)), gyro)
    watchdog._on_timer()
    assert watchdog._initial_pose_pub.messages == []

    for _ in range(100):
        stamp += 0.01
        now[0] += 0.01
        watchdog._on_imu(_tilted_imu(stamp, 0.0), gyro)
    watchdog._on_timer()
    assert len(watchdog._initial_pose_pub.messages) == 1


def test_seed_is_published_after_settle_timeout(clocked):
    watchdog, now = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(4.85, 9.50, -1.5, 1.0))
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.1, w=0.5))
    watchdog._trigger_recovery('test', {})
    assert watchdog._initial_pose_pub.messages == []
    now[0] += watchdog._seed_settle_timeout + 0.1
    watchdog._on_timer()
    assert len(watchdog._initial_pose_pub.messages) == 1


def test_new_goals_are_cancelled_during_recovery(clocked):
    """2026-10-23: docking re-sent its staging goal after the first cancel."""
    from action_msgs.msg import GoalStatus, GoalStatusArray
    watchdog, now = clocked
    cancelled = []
    watchdog._cancel_action = cancelled.append
    status = GoalStatusArray()
    status.status_list.append(GoalStatus(status=GoalStatus.STATUS_EXECUTING))

    watchdog._on_action_status(status, '/navigate_to_pose')
    assert cancelled == []

    watchdog._trigger_recovery('test', {})
    now[0] += watchdog._cancel_delay + 0.01
    watchdog._on_timer()
    watchdog._on_action_status(status, '/navigate_to_pose')
    assert cancelled == ['/navigate_to_pose']


def _where(x=11.1, y=10.75, yaw_deg=-88.0, verdict='amcl_suspect', fit=0.88, margin=0.25,
           operator_pick=False):
    return String(data=json.dumps({
        'verdict': verdict, 'x': x, 'y': y, 'yaw_deg': yaw_deg, 'room': 'master_bedroom',
        'fit': fit, 'margin': margin, 'amcl_fit': 0.24, 'amcl_distance_m': 9.2,
        'operator_pick': operator_pick}))


def test_where_am_i_seeds_after_consistent_confident_guesses(clocked):
    """2026-11-29: started in the master doorway, AMCL at the dock seed."""
    watchdog, _ = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(7.88, 2.11, 0.0, 1.0))
    watchdog._on_where_am_i(_where())
    # The first suspect pauses navigation and asks again; it does not seed.
    assert watchdog._recovery_stage == 'verify'
    assert watchdog._active_pub.messages[-1].data is True
    assert watchdog._initial_pose_pub.messages == []
    watchdog._on_where_am_i(_where(x=11.12))

    assert watchdog._recovery_stage == 'local'
    seed = watchdog._initial_pose_pub.messages[-1]
    assert seed.pose.pose.position.x == pytest.approx(11.12)
    assert seed.pose.pose.position.y == pytest.approx(10.75)
    assert WATCHDOG._yaw(seed.pose.pose.orientation) == pytest.approx(math.radians(-88.0))
    assert seed.pose.covariance[0] == pytest.approx(0.15 ** 2)
    assert watchdog._active_pub.messages[-1].data is True
    assert watchdog._anchor is None


@pytest.mark.parametrize('second', [
    {'x': 4.0},                    # a different place
    {'margin': 0.03},              # ambiguous
    {'fit': 0.4},                  # poor fit
    {'verdict': 'agrees'},
])
def test_where_am_i_does_not_seed_without_a_confirmed_confident_guess(clocked, second):
    watchdog, _ = clocked
    watchdog._on_where_am_i(_where())
    watchdog._on_where_am_i(_where(**second))
    # 'agrees' ends the check at once; anything else counts toward giving up.
    assert watchdog._recovery_stage == ('idle' if second.get('verdict') else 'verify')
    assert watchdog._initial_pose_pub.messages == []


def test_where_am_i_replaces_a_wrong_anchor_seed_during_recovery(clocked):
    watchdog, now = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(7.88, 2.11, 0.0, 1.0))
    watchdog._trigger_recovery('sustained scan/map mismatch', {})
    assert watchdog._initial_pose_pub.messages[-1].pose.pose.position.x == pytest.approx(7.88)

    watchdog._on_where_am_i(_where())
    watchdog._on_where_am_i(_where())
    assert watchdog._initial_pose_pub.messages[-1].pose.pose.position.x == pytest.approx(11.1)
    # A third guess while that seed converges does not reseed again.
    count = len(watchdog._initial_pose_pub.messages)
    now[0] += 1.0
    watchdog._on_where_am_i(_where())
    watchdog._on_where_am_i(_where())
    assert len(watchdog._initial_pose_pub.messages) == count


def test_own_seed_is_ignored_but_operator_pose_ends_recovery(clocked):
    watchdog, _ = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(8.30, 2.46, 0.0, 1.0))
    watchdog._trigger_recovery('confirmed IMU shock', {})
    watchdog._on_initial_pose(watchdog._initial_pose_pub.messages[-1])
    assert watchdog._recovery_stage == 'local'

    watchdog._on_initial_pose(_amcl(3.0, 4.0, 1.0, 2.0))
    assert watchdog._recovery_stage == 'idle'
    assert watchdog._anchor is None
    assert watchdog._active_pub.messages[-1].data is False
    # AMCL's jump to the operator's pose is not a discontinuity.
    watchdog._on_amcl(_amcl(3.0, 4.0, 1.0, 2.1))
    watchdog._on_amcl(_amcl(3.0, 4.0, 1.0, 2.2))
    assert watchdog._recovery_stage == 'idle'


def test_where_am_i_check_gives_up_after_unconfirmed_answers(clocked):
    watchdog, _ = clocked
    watchdog._on_where_am_i(_where())
    assert watchdog._recovery_stage == 'verify'
    for _ in range(3):
        watchdog._on_where_am_i(_where(verdict='differs', fit=0.5))
    assert watchdog._recovery_stage == 'idle'
    assert watchdog._active_pub.messages[-1].data is False
    assert watchdog._initial_pose_pub.messages == []


def test_where_am_i_check_asks_again_once_still_and_times_out(clocked):
    watchdog, now = clocked
    calls = []

    class _Future:

        def add_done_callback(self, callback):
            callback(self)

    class _Client:

        def service_is_ready(self):
            return True

        def call_async(self, request):
            calls.append(request)
            return _Future()

    watchdog._guess_client = _Client()
    watchdog._on_where_am_i(_where())
    now[0] += 1.0
    watchdog._on_timer()
    assert calls == []                  # not before verify_period_s
    now[0] += 1.5
    watchdog._on_timer()
    assert len(calls) == 1
    now[0] += 30.0
    watchdog._on_timer()
    assert watchdog._recovery_stage == 'idle'


def test_operator_pick_seeds_at_once(clocked):
    watchdog, _ = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(7.88, 2.11, 0.0, 1.0))
    watchdog._on_where_am_i(_where(margin=0.01, fit=0.5, operator_pick=True))
    assert watchdog._recovery_stage == 'local'
    assert watchdog._initial_pose_pub.messages[-1].pose.pose.position.x == pytest.approx(11.1)


def test_where_am_i_vetoes_a_wrong_recovery_and_anchor(clocked):
    """2026-11-29: the fit check confirmed the dock seed 9 m from the robot."""
    watchdog, now = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(7.88, 2.11, 0.0, 1.0))
    watchdog._recovery_stage = 'local'   # e.g. after a dock-seed recovery
    watchdog._recovery_started = now[0] - 10.0
    watchdog._scan_fit_ready = lambda: True
    watchdog._fit_at = lambda pose: _fit(0.37, 0.38)
    assert watchdog._recovery_fit_ok()
    watchdog._wai_guess = WATCHDOG.Pose2D(11.1, 10.75, -1.5)
    watchdog._wai_time = now[0]
    assert watchdog._where_am_i_veto()
    assert not watchdog._recovery_fit_ok()
    # A trusted pose is not taken either.
    watchdog._recovery_stage = 'idle'
    watchdog._anchor = None
    watchdog._on_amcl(_amcl(7.88, 2.11, 0.0, 1.2))
    assert watchdog._anchor is None
    # A stale guess no longer vetoes.
    now[0] += 30.0
    assert not watchdog._where_am_i_veto()


def test_where_am_i_check_survives_a_lost_reply(clocked):
    """A where_am_i restart mid-call must not leave the check waiting."""
    watchdog, now = clocked
    calls = []

    class _Future:

        def add_done_callback(self, callback):
            pass                        # the reply never comes

    class _Client:

        def service_is_ready(self):
            return True

        def call_async(self, request):
            calls.append(now[0])
            return _Future()

    watchdog._guess_client = _Client()
    watchdog._on_where_am_i(_where())
    now[0] += 2.5
    watchdog._on_timer()
    assert len(calls) == 1
    now[0] += 3.0
    watchdog._on_timer()
    assert len(calls) == 1              # still waiting for the answer
    now[0] += 3.0
    watchdog._on_timer()
    assert len(calls) == 2              # given up on it; asked again
    # A new check does not inherit an open call.
    watchdog._finish_recovery('test')
    assert watchdog._verify_request_sent is None


def test_no_new_check_right_after_one_ends(clocked):
    """A guess flipping between two places must not pause every 10 s."""
    watchdog, now = clocked
    watchdog._on_where_am_i(_where())
    watchdog._on_where_am_i(_where(verdict='agrees'))
    assert watchdog._recovery_stage == 'idle'
    now[0] += 10.0
    watchdog._on_where_am_i(_where(x=4.0))
    assert watchdog._recovery_stage == 'idle'
    # An operator's pick is not held back.
    watchdog._on_where_am_i(_where(x=4.0, operator_pick=True))
    assert watchdog._recovery_stage != 'idle'


def test_check_starts_again_after_the_cooldown(clocked):
    watchdog, now = clocked
    watchdog._on_where_am_i(_where())
    watchdog._on_where_am_i(_where(verdict='agrees'))
    now[0] += watchdog._verify_cooldown + 1.0
    watchdog._on_where_am_i(_where(x=4.0))
    assert watchdog._recovery_stage == 'verify'


def test_operator_pose_clears_the_where_am_i_streak(clocked):
    """An old guess must not count as the second one after /initialpose."""
    watchdog, now = clocked
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(7.88, 2.11, 0.0, 1.0))
    watchdog._on_where_am_i(_where())
    assert watchdog._global_streak == 1
    watchdog._on_initial_pose(_amcl(3.0, 4.0, 1.0, 2.0))
    assert watchdog._global_streak == 0 and watchdog._global_guess is None
    now[0] += watchdog._verify_cooldown + 1.0
    watchdog._on_where_am_i(_where())
    assert watchdog._initial_pose_pub.messages == []


@pytest.mark.parametrize('fit, recovers', [
    (_fit(0.55, 0.58), False),   # scan fits AMCL's pose: dismissed
    (_fit(0.20, 0.60), True),    # poor fit: a real twist, recover
])
def test_heading_disagreement_needs_a_poor_scan_fit(clocked, fit, recovers):
    """2026-11-29: door-lip slip plus docking turns cancelled docking with AMCL right."""
    watchdog, now = clocked
    watchdog._scan_fit_ready = lambda: True
    watchdog._fit_at = lambda pose: fit
    _drive_dock_twist(watchdog, now, wheel_yaw_rate=0.0)
    assert (watchdog._recovery_stage == 'local') is recovers


# --- Minimal configuration: only odom_topic, no wheel odometry, gyro or shock IMUs.

@pytest.fixture
def minimal():
    """Watchdog with every optional input left at its default ('' / [])."""
    context = Context()
    rclpy.init(context=context)
    node = LocalizationWatchdog(context=context)
    now = [100.0]
    node._now = lambda: now[0]
    node._initial_pose_pub = _Recorder()
    node._active_pub = _Recorder()
    node._cancel_navigation = lambda: None
    node._request_nomotion_update = lambda _now: None
    try:
        yield node, now
    finally:
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_optional_inputs_default_to_disabled(minimal):
    watchdog, _ = minimal
    assert watchdog._imu_topics == []
    assert watchdog._heading_gyro_topic == ''
    assert watchdog._parameter('wheel_odom_topic') == ''
    assert watchdog._parameter('cancel_actions') == [
        '/navigate_to_pose', '/navigate_through_poses']
    assert watchdog._hardware_id == 'robot'


def test_minimal_config_seeds_from_fused_odometry(minimal):
    watchdog, now = minimal
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_amcl(_amcl(8.30, 2.46, 0.0, 1.0))
    watchdog._on_odom(_odom(0.5, 0.0, 0.0, 2.0))

    watchdog._trigger_recovery('sustained poor AMCL covariance', {})

    seed = watchdog._initial_pose_pub.messages[-1]
    assert seed.pose.pose.position.x == pytest.approx(8.80)
    assert seed.pose.pose.position.y == pytest.approx(2.46)
    # No gyro: the heading-disagreement check stays at zero.
    assert watchdog._heading_disagreement == 0.0


def test_minimal_config_stillness_comes_from_fused_odometry(minimal):
    watchdog, now = minimal
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0, w=0.5))
    assert not watchdog._is_stationary()
    assert watchdog._still_reference() is watchdog._latest_odom
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.1))
    assert watchdog._is_stationary()
    # Without a gyro the robot always counts as level.
    assert watchdog._is_level()


def test_stale_wheel_odometry_falls_back_to_fused_odometry(clocked):
    watchdog, now = clocked
    watchdog._on_wheel_odom(_odom(0.0, 0.0, 0.0, 1.0))
    watchdog._on_odom(_odom(0.0, 0.0, 0.0, 1.0))
    assert watchdog._still_reference() is watchdog._latest_wheel_odom
    now[0] += 1.0
    assert watchdog._still_reference() is watchdog._latest_odom
