"""Livox mount rotation from the lidar frame into the drone body frame.

Both frames are x forward, y left, z up. The returned matrix maps a lidar
vector into the drone frame: v_drone = R @ v_lidar.
"""

from __future__ import annotations

import math

import numpy as np

# Flight mount: lidar +X aligned with the drone nose, yaw 0.
# The finned side is the low side, so lidar +X is tilted down by 20 degrees.
DEFAULT_MOUNT_ROLL_DEG = 0.0
DEFAULT_MOUNT_PITCH_DEG = -20.0
DEFAULT_MOUNT_YAW_DEG = 0.0


def _rot_x(roll_rad: float) -> np.ndarray:
    c = math.cos(roll_rad)
    s = math.sin(roll_rad)
    # Positive roll lifts the lidar left side.
    return np.array(((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c)), dtype=np.float64)


def _rot_y_nose_up(pitch_rad: float) -> np.ndarray:
    c = math.cos(pitch_rad)
    s = math.sin(pitch_rad)
    # Positive pitch lifts the lidar +X axis.
    return np.array(((c, 0.0, -s), (0.0, 1.0, 0.0), (s, 0.0, c)), dtype=np.float64)


def _rot_z(yaw_rad: float) -> np.ndarray:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    # Positive yaw turns lidar +X toward the drone's left.
    return np.array(((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0)), dtype=np.float64)


def mount_rotation(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Rotation that takes lidar-frame vectors into the drone body frame."""
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    return _rot_z(yaw) @ _rot_y_nose_up(pitch) @ _rot_x(roll)


def tilt_from_accel(ax: float, ay: float, az: float) -> tuple[float, float]:
    """Lidar pitch and roll from a still accelerometer sample, in degrees.

    The Livox accelerometer reports specific force in g, along the same axes
    as the point cloud. With the drone held level, these angles are the
    mount pitch and mount roll: positive pitch lifts lidar +X, and positive
    roll lifts the lidar left side.
    """
    pitch = math.degrees(math.atan2(ax, math.hypot(ay, az)))
    roll = math.degrees(math.atan2(ay, az))
    return pitch, roll


def tilt_from_fc_accel(ax: float, ay: float, az: float) -> tuple[float, float]:
    """Flight-controller pitch and roll from a still RAW_IMU sample, in degrees.

    ArduPilot RAW_IMU is body FRD: X forward, Y right, Z down. When the
    aircraft is level, Z is about -1 g. Positive pitch lifts the nose.
    Positive roll drops the right side.
    """
    pitch = math.degrees(math.atan2(ax, math.hypot(ay, az)))
    roll = math.degrees(math.atan2(-ay, -az))
    return pitch, roll


def rotate_vectors(rotation: np.ndarray, vectors: np.ndarray) -> np.ndarray:
    pts = np.asarray(vectors, dtype=np.float64)
    if pts.size == 0:
        return pts.reshape(0, 3)
    return (rotation @ pts.reshape(-1, 3).T).T
