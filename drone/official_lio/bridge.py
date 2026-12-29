#!/usr/bin/env python3
"""Publish official FAST-LIO pose and Mid-360 IMU as JSON for the calibrate page."""

from __future__ import annotations

import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

GRAVITY = 9.81
MAX_SAMPLE_AGE_S = 0.40
MAX_DT_S = 0.50
MIN_DT_S = 0.001


def quat_to_rot(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        (
            (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
        ),
        dtype=np.float64,
    )


def stamp_seconds(msg: Odometry) -> float:
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


class Bridge(Node):
    def __init__(self, mount_r: np.ndarray, mount_roll: float, mount_pitch: float, mount_yaw: float) -> None:
        super().__init__("fastlio_bridge")
        self.mount_r = mount_r
        self.mount = {"roll": float(mount_roll), "pitch": float(mount_pitch), "yaw": float(mount_yaw)}
        self.lock = threading.Lock()
        self.imu = None
        self.pose = self._empty_pose()
        self.origin_p = None
        self.origin_r = None
        self.last_drone = None
        self.last_stamp = None
        self.seq = 0
        self.create_subscription(Imu, "/livox/imu", self._on_imu, 50)
        self.create_subscription(Odometry, "/Odometry", self._on_odom, 20)

    def _empty_pose(self) -> dict:
        return {
            "valid": False,
            "stamp": 0.0,
            "seq": 0,
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "vx": 0.0,
            "vy": 0.0,
            "vz": 0.0,
            "vx_diff": 0.0,
            "vy_diff": 0.0,
            "vz_diff": 0.0,
            "diff_valid": False,
            "vel_source": "",
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.0,
        }

    def _reset_locked(self) -> None:
        self.origin_p = None
        self.origin_r = None
        self.last_drone = None
        self.last_stamp = None
        self.pose = self._empty_pose()

    def _on_imu(self, msg: Imu) -> None:
        accel = np.array(
            (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z),
            dtype=np.float64,
        )
        # Livox ROS IMU acceleration is m/s^2. The calibrate page expects g.
        if float(np.linalg.norm(accel)) > 3.0:
            accel = accel / GRAVITY
        gyro = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        with self.lock:
            self.imu = {"gyro": list(gyro), "accel_g": [float(v) for v in accel]}

    def _on_odom(self, msg: Odometry) -> None:
        stamp = stamp_seconds(msg)
        now = time.time()
        if stamp <= 0.0:
            return
        age = now - stamp
        if age > MAX_SAMPLE_AGE_S or age < -0.20:
            return

        p = np.array(
            (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z),
            dtype=np.float64,
        )
        q = msg.pose.pose.orientation
        rot = quat_to_rot(q.x, q.y, q.z, q.w)
        vel_world = np.array(
            (msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z),
            dtype=np.float64,
        )
        filter_vel_present = float(msg.twist.covariance[0]) > 0.0

        with self.lock:
            if self.last_stamp is not None:
                if stamp == self.last_stamp:
                    return
                if stamp < self.last_stamp:
                    # Estimator or clock reset. Drop the old origin and velocity.
                    self._reset_locked()

            if self.origin_p is None:
                self.origin_p = p.copy()
                self.origin_r = rot.copy()

            # Express the FAST-LIO world displacement in the drone frame.
            delta_lidar = self.origin_r.T @ (p - self.origin_p)
            delta_drone = self.mount_r @ delta_lidar
            drone_rot = self.mount_r @ (self.origin_r.T @ rot) @ self.mount_r.T
            # state_point.vel is world-frame IMU velocity. Rotate it the same way
            # as a world displacement: v_drone = mount_r @ origin_r.T @ v_world.
            vel_drone = self.mount_r @ (self.origin_r.T @ vel_world)

            diff_valid = False
            vel_diff = np.zeros(3)
            if self.last_drone is not None and self.last_stamp is not None:
                dt = stamp - self.last_stamp
                if MIN_DT_S < dt < MAX_DT_S:
                    vel_diff = (delta_drone - self.last_drone) / dt
                    diff_valid = True

            if filter_vel_present:
                velocity = vel_drone
                vel_source = "filter"
            elif diff_valid:
                velocity = vel_diff
                vel_source = "diff"
            else:
                # Do not reuse a previous velocity after an invalid dt or reset.
                self.last_drone = delta_drone.copy()
                self.last_stamp = stamp
                self.pose = self._empty_pose()
                return

            self.last_drone = delta_drone.copy()
            self.last_stamp = stamp
            self.seq += 1
            # Drone frame is x forward, y left, z up. Positive pitch lifts the nose.
            roll = math.atan2(float(drone_rot[2, 1]), float(drone_rot[2, 2]))
            pitch = math.asin(max(-1.0, min(1.0, float(drone_rot[2, 0]))))
            yaw = math.atan2(float(drone_rot[1, 0]), float(drone_rot[0, 0]))
            self.pose = {
                "valid": True,
                "stamp": float(stamp),
                "seq": int(self.seq),
                "x": float(delta_drone[0]),
                "y": float(delta_drone[1]),
                "z": float(delta_drone[2]),
                "vx": float(velocity[0]),
                "vy": float(velocity[1]),
                "vz": float(velocity[2]),
                "vx_diff": float(vel_diff[0]) if diff_valid else 0.0,
                "vy_diff": float(vel_diff[1]) if diff_valid else 0.0,
                "vz_diff": float(vel_diff[2]) if diff_valid else 0.0,
                "diff_valid": bool(diff_valid),
                "vel_source": vel_source,
                "roll": float(roll),
                "pitch": float(pitch),
                "yaw": float(yaw),
            }

    def snapshot(self) -> dict:
        with self.lock:
            pose = dict(self.pose)
            if pose.get("valid"):
                age = time.time() - float(pose.get("stamp") or 0.0)
                if age > MAX_SAMPLE_AGE_S:
                    pose = self._empty_pose()
            return {"imu": self.imu, "pose": pose, "mount": dict(self.mount)}


def mount_rotation(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    rx = np.array(
        ((1.0, 0.0, 0.0), (0.0, math.cos(roll), -math.sin(roll)), (0.0, math.sin(roll), math.cos(roll))),
        dtype=np.float64,
    )
    ry = np.array(
        ((math.cos(pitch), 0.0, -math.sin(pitch)), (0.0, 1.0, 0.0), (math.sin(pitch), 0.0, math.cos(pitch))),
        dtype=np.float64,
    )
    rz = np.array(
        ((math.cos(yaw), -math.sin(yaw), 0.0), (math.sin(yaw), math.cos(yaw), 0.0), (0.0, 0.0, 1.0)),
        dtype=np.float64,
    )
    return rz @ ry @ rx


def main() -> None:
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8091)
    parser.add_argument("--mount-roll", type=float, default=0.0)
    parser.add_argument("--mount-pitch", type=float, default=-20.0)
    parser.add_argument("--mount-yaw", type=float, default=180.0)
    args = parser.parse_args()

    rclpy.init()
    bridge = Bridge(
        mount_rotation(args.mount_roll, args.mount_pitch, args.mount_yaw),
        args.mount_roll,
        args.mount_pitch,
        args.mount_yaw,
    )

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args) -> None:
            return

        def do_GET(self) -> None:
            if self.path != "/api/lio":
                self.send_response(404)
                self.end_headers()
                return
            body = json.dumps(bridge.snapshot()).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"[bridge] http://{args.host}:{args.port}/api/lio", flush=True)
    try:
        rclpy.spin(bridge)
    finally:
        server.shutdown()
        bridge.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
