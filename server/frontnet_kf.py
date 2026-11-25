"""
1:1 Python recreation of the PULP-Frontnet / NanoCockpit Kalman filter.

Ported directly from idsia-robotics/nanocockpit:
  - src/stm32/app/include/frontnet_types.h
  - src/stm32/app/include/frontnet_config.h (FRONTNET_KF_DEFAULT_CONFIG)
  - src/stm32/app/include/frontnet_kf.h
  - src/stm32/app/src/frontnet_kf.c

Timestamps use float seconds (dt = timestamp - last_update).
Numeric precision uses pure Python standard library float.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Optional


@dataclass
class Point:
    timestamp: float = 0.0  # [s]
    x: float = 0.0          # [m]
    y: float = 0.0          # [m]
    z: float = 0.0          # [m]


@dataclass
class Velocity:
    timestamp: float = 0.0  # [s]
    x: float = 0.0          # [m/s]
    y: float = 0.0          # [m/s]
    z: float = 0.0          # [m/s]


@dataclass
class Attitude:
    timestamp: float = 0.0  # [s]
    roll: float = 0.0       # [rad] or [rad/s]
    pitch: float = 0.0      # [rad] or [rad/s]
    yaw: float = 0.0        # [rad] or [rad/s]


@dataclass
class Pose:
    position: Point = field(default_factory=Point)
    attitude: Attitude = field(default_factory=Attitude)


@dataclass
class Twist:
    linear: Velocity = field(default_factory=Velocity)
    angular: Attitude = field(default_factory=Attitude)


@dataclass
class Odometry:
    pose: Pose = field(default_factory=Pose)
    twist: Twist = field(default_factory=Twist)


def normalize_angle(alpha: float) -> float:
    alpha = math.fmod(alpha, 2.0 * math.pi)

    if alpha > math.pi:
        alpha -= 2.0 * math.pi
    elif alpha < -math.pi:
        alpha += 2.0 * math.pi

    return alpha


def set_odom_from_pose(pose: Pose) -> Odometry:
    return Odometry(
        pose=Pose(
            position=Point(
                timestamp=pose.position.timestamp,
                x=pose.position.x,
                y=pose.position.y,
                z=pose.position.z,
            ),
            attitude=Attitude(
                timestamp=pose.attitude.timestamp,
                roll=pose.attitude.roll,
                pitch=pose.attitude.pitch,
                yaw=pose.attitude.yaw,
            ),
        ),
        twist=Twist(
            linear=Velocity(timestamp=0.0, x=0.0, y=0.0, z=0.0),
            angular=Attitude(timestamp=0.0, roll=0.0, pitch=0.0, yaw=0.0),
        ),
    )


@dataclass
class KfD1State:
    # Position [m] or [rad]
    x: float = 0.0

    # Velocity [m/s] or [rad/s]
    v: float = 0.0

    # Covariance
    p_xx: float = 0.0
    p_vv: float = 0.0
    p_xv: float = 0.0


@dataclass
class KfD1:
    # The estimated component is an angle which should be normalized to [-pi; pi]
    angle: bool

    # Variance of observation noise (i.e., inference)
    r_xx: float

    # Variance of process noise (i.e., acceleration)
    q_vv: float

    # Current state estimate
    state: KfD1State = field(default_factory=KfD1State)


@dataclass
class FrontnetKf:
    x: KfD1
    y: KfD1
    z: KfD1
    phi: KfD1

    # Disable Kalman filter and return the subject pose unfiltered, for test purposes
    bypass_filter: bool = False

    last_update: Optional[float] = None


def frontnet_kf_default_config() -> FrontnetKf:
    # Theoretically tuned for 30 Hz body-frame (stationary-drone) tracking:
    #   - r_xx from Allan / first-difference white-noise variance of GAP8 logs
    #   - q_vv scaled for bounded indoor walking + clamped drone motion at 30 Hz
    #   - p_vv initialized to realistic initial speed uncertainty to prevent frame-2 velocity spikes
    # (Upstream NanoCockpit 48 Hz odom-frame defaults were:
    #  x/y: r_xx=0.012, q_vv=16.0, p_vv=10.0; z: r_xx=0.024, q_vv=6.0, p_vv=10.0;
    #  phi: r_xx=0.080, q_vv=16.0, p_vv=10.0)
    return FrontnetKf(
        bypass_filter=False,
        x=KfD1(
            angle=False,
            r_xx=0.015,
            q_vv=2.0,
            state=KfD1State(p_xx=100.0, p_xv=0.0, p_vv=0.25),
        ),
        y=KfD1(
            angle=False,
            r_xx=0.008,
            q_vv=2.0,
            state=KfD1State(p_xx=100.0, p_xv=0.0, p_vv=0.25),
        ),
        z=KfD1(
            angle=False,
            r_xx=0.005,
            q_vv=0.25,
            state=KfD1State(p_xx=100.0, p_xv=0.0, p_vv=0.10),
        ),
        phi=KfD1(
            angle=True,
            r_xx=0.025,
            q_vv=1.5,
            state=KfD1State(p_xx=10.0, p_xv=0.0, p_vv=0.50),
        ),
        last_update=None,
    )


def _kf_d1_update(kf: KfD1, x_new: float, dt: float) -> None:
    q_vv = kf.q_vv * (dt * dt)

    x_ = kf.state.x + kf.state.v * dt
    v_ = kf.state.v
    p_xx_ = kf.state.p_xx + 2.0 * kf.state.p_xv * dt + kf.state.p_vv * (dt * dt)
    p_xv_ = kf.state.p_xv + kf.state.p_vv * dt
    p_vv_ = kf.state.p_vv + q_vv

    y = x_new - x_
    s = kf.r_xx + p_xx_

    if kf.angle:
        y = normalize_angle(y)

    kf.state.x = x_ + y * p_xx_ / s
    kf.state.v = v_ + y * p_xv_ / s
    kf.state.p_xx = p_xx_ - p_xx_ * p_xx_ / s
    kf.state.p_xv = p_xv_ - p_xx_ * p_xv_ / s
    kf.state.p_vv = p_vv_ - p_xv_ * p_xv_ / s


def frontnet_kf_update(kf: FrontnetKf, subject_pose: Pose) -> Odometry:
    if kf.bypass_filter:
        return set_odom_from_pose(subject_pose)

    timestamp = subject_pose.position.timestamp
    dt = 0.0
    if kf.last_update is not None:
        dt = timestamp - kf.last_update

    _kf_d1_update(kf.x, subject_pose.position.x, dt)
    _kf_d1_update(kf.y, subject_pose.position.y, dt)
    _kf_d1_update(kf.z, subject_pose.position.z, dt)
    _kf_d1_update(kf.phi, subject_pose.attitude.yaw, dt)

    kf.last_update = timestamp

    return Odometry(
        pose=Pose(
            position=Point(
                timestamp=timestamp,
                x=kf.x.state.x,
                y=kf.y.state.x,
                z=kf.z.state.x,
            ),
            attitude=Attitude(
                timestamp=timestamp,
                roll=0.0,
                pitch=0.0,
                yaw=kf.phi.state.x,
            ),
        ),
        twist=Twist(
            linear=Velocity(
                timestamp=timestamp,
                x=kf.x.state.v,
                y=kf.y.state.v,
                z=kf.z.state.v,
            ),
            angular=Attitude(
                timestamp=timestamp,
                roll=0.0,
                pitch=0.0,
                yaw=kf.phi.state.v,
            ),
        ),
    )
