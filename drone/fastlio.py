"""Live FAST-LIO2 estimator for Mid-360S lidar and IMU.

This follows the FAST-LIO2 pipeline: IMU forward propagation, iterated
point-to-plane updates, and an incremental voxel map. The official HKU-MARS
implementation is C++/ROS; this module runs the same estimator directly on
the Livox UDP scans already received by the Pi.
"""

from __future__ import annotations

import math
import threading
import time

import numpy as np

GRAVITY = 9.81
MAX_MATCH_POINTS = 700
MAX_MAP_POINTS_PER_VOXEL = 16
MAP_VOXEL = 0.10
MAX_MAPPING_POINTS = 2400


def skew(v: np.ndarray) -> np.ndarray:
    x, y, z = v
    return np.array(((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0)), dtype=np.float64)


def exp_so3(rotvec: np.ndarray) -> np.ndarray:
    theta = float(np.linalg.norm(rotvec))
    if theta < 1e-12:
        return np.eye(3) + skew(rotvec)
    axis = rotvec / theta
    k = skew(axis)
    return np.eye(3) + math.sin(theta) * k + (1.0 - math.cos(theta)) * (k @ k)


def orthonormalize(rot: np.ndarray) -> np.ndarray:
    u, _s, vt = np.linalg.svd(rot)
    out = u @ vt
    if np.linalg.det(out) < 0:
        u[:, -1] *= -1
        out = u @ vt
    return out


class VoxelMap:
    def __init__(self, voxel: float = 0.35):
        self.voxel = voxel
        self.cells: dict[tuple[int, int, int], list[np.ndarray]] = {}
        self.planes: dict[tuple[int, int, int], tuple[np.ndarray, np.ndarray] | None] = {}

    def _key(self, point: np.ndarray) -> tuple[int, int, int]:
        idx = np.floor(point / self.voxel).astype(int)
        return int(idx[0]), int(idx[1]), int(idx[2])

    def insert(self, points: np.ndarray) -> None:
        for point in points:
            key = self._key(point)
            bucket = self.cells.setdefault(key, [])
            if len(bucket) >= MAX_MAP_POINTS_PER_VOXEL:
                continue
            bucket.append(point.copy())
            self.planes.pop(key, None)

    def plane(self, point: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
        key = self._key(point)
        cached = self.planes.get(key, False)
        if cached is not False:
            return cached
        cx, cy, cz = key
        neighbors: list[np.ndarray] = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    neighbors.extend(self.cells.get((cx + dx, cy + dy, cz + dz), ()))
        fitted = self._fit_plane(neighbors)
        self.planes[key] = fitted
        return fitted

    def _fit_plane(self, neighbors: list[np.ndarray]) -> tuple[np.ndarray, np.ndarray] | None:
        if len(neighbors) < 8:
            return None
        pts = np.asarray(neighbors, dtype=np.float64)
        center = pts.mean(axis=0)
        cov = (pts - center).T @ (pts - center)
        evals, evecs = np.linalg.eigh(cov)
        if evals[0] > 0.04 or evals[0] > 0.12 * max(evals[1], 1e-9):
            return None
        normal = evecs[:, 0]
        if normal[2] < 0:
            normal = -normal
        return normal, center


class FastLIO2:
    def __init__(self) -> None:
        self.R = np.eye(3)
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.bg = np.zeros(3)
        self.ba = np.zeros(3)
        self.g = np.array((0.0, 0.0, -GRAVITY))
        self.map = VoxelMap()
        self.initialized = False
        self.map_ready = False
        self.last_imu_t: float | None = None
        self.last_scan_t: float | None = None
        self.last_scan_p = np.zeros(3)
        self.init_acc: list[np.ndarray] = []
        self.init_gyr: list[np.ndarray] = []
        self.lock = threading.Lock()
        self.updates = 0
        self.mapping_voxels: dict[tuple[int, int, int], np.ndarray] = {}

    def pose(self) -> dict:
        with self.lock:
            yaw = math.atan2(self.R[1, 0], self.R[0, 0])
            return {
                "valid": self.initialized and self.map_ready,
                "x": float(self.p[0]),
                "y": float(self.p[1]),
                "z": float(self.p[2]),
                "vx": float(self.v[0]),
                "vy": float(self.v[1]),
                "vz": float(self.v[2]),
                "yaw": yaw,
                "updates": self.updates,
                "map_points": len(self.mapping_voxels),
            }

    def add_imu(self, timestamp_s: float, gyro: tuple[float, float, float], accel_g: tuple[float, float, float]) -> None:
        gyro_v = np.asarray(gyro, dtype=np.float64)
        acc = np.asarray(accel_g, dtype=np.float64) * GRAVITY
        with self.lock:
            if not self.initialized:
                self.init_gyr.append(gyro_v)
                self.init_acc.append(acc)
                if len(self.init_acc) >= 40:
                    self._initialize_locked()
                return
            if self.last_imu_t is None:
                self.last_imu_t = timestamp_s
                return
            dt = timestamp_s - self.last_imu_t
            self.last_imu_t = timestamp_s
            if dt <= 0.0:
                return
            if dt > 0.25:
                dt = 0.25
            self._propagate_locked(gyro_v, acc, dt)

    def add_scan(self, points_xyz: np.ndarray) -> None:
        if points_xyz.size == 0:
            return
        raw = np.asarray(points_xyz, dtype=np.float64)
        ranges = np.linalg.norm(raw, axis=1)
        raw = raw[(ranges > 0.4) & (ranges < 30.0)]
        mapping_pts = raw
        if len(mapping_pts) > MAX_MAPPING_POINTS:
            mapping_pts = mapping_pts[:: max(1, len(mapping_pts) // MAX_MAPPING_POINTS)]
        pts = raw
        if len(pts) > MAX_MATCH_POINTS:
            pts = pts[:: max(1, len(pts) // MAX_MATCH_POINTS)]
        if len(pts) < 40:
            return
        with self.lock:
            if not self.initialized:
                return
            if not self.map_ready:
                world = (self.R @ pts.T).T + self.p
                self.map.insert(world)
                self._insert_mapping_locked((self.R @ mapping_pts.T).T + self.p)
                self.map_ready = True
                self.last_scan_p = self.p.copy()
                self.last_scan_t = time.time()
                self.updates += 1
                return
            matched = self._update_locked(pts)
            if matched:
                world = (self.R @ pts.T).T + self.p
                self.map.insert(world[::2])
                self._insert_mapping_locked((self.R @ mapping_pts.T).T + self.p)
                self._refresh_velocity_locked()
            self.updates += 1

    def mapped_points_lio(self) -> np.ndarray:
        with self.lock:
            if not self.mapping_voxels:
                return np.zeros((0, 3), dtype=np.float64)
            return np.vstack(list(self.mapping_voxels.values()))

    def _insert_mapping_locked(self, points_lio: np.ndarray) -> None:
        for point in points_lio:
            key = tuple(np.floor(point / MAP_VOXEL).astype(int))
            if key not in self.mapping_voxels:
                self.mapping_voxels[key] = point.copy()

    def _initialize_locked(self) -> None:
        acc = np.mean(self.init_acc, axis=0)
        gyr = np.mean(self.init_gyr, axis=0)
        norm = float(np.linalg.norm(acc))
        if norm < 1.0:
            return
        self.bg = gyr
        # Align body gravity with world +Z, matching Livox specific force at rest.
        z_axis = acc / norm
        x_hint = np.array((1.0, 0.0, 0.0))
        if abs(float(z_axis @ x_hint)) > 0.9:
            x_hint = np.array((0.0, 1.0, 0.0))
        y_axis = np.cross(z_axis, x_hint)
        y_axis /= np.linalg.norm(y_axis)
        x_axis = np.cross(y_axis, z_axis)
        self.R = orthonormalize(np.column_stack((x_axis, y_axis, z_axis)))
        self.g = np.array((0.0, 0.0, -GRAVITY))
        self.initialized = True
        self.last_imu_t = None

    def _propagate_locked(self, gyro: np.ndarray, acc: np.ndarray, dt: float) -> None:
        omega = gyro - self.bg
        acc_body = acc - self.ba
        acc_world = self.R @ acc_body + self.g
        self.p = self.p + self.v * dt + 0.5 * acc_world * dt * dt
        self.v = self.v + acc_world * dt
        self.R = orthonormalize(self.R @ exp_so3(omega * dt))

    def _update_locked(self, points_body: np.ndarray) -> bool:
        matched_any = False
        for _ in range(4):
            world = (self.R @ points_body.T).T + self.p
            jacobians = []
            residuals = []
            for pb, pw in zip(points_body, world):
                plane = self.map.plane(pw)
                if plane is None:
                    continue
                normal, center = plane
                residual = float(normal @ (pw - center))
                if abs(residual) > 0.45:
                    continue
                j_rot = -normal @ self.R @ skew(pb)
                jacobians.append(np.concatenate((normal, j_rot)))
                residuals.append(residual)
            if len(residuals) < 25:
                return matched_any
            matched_any = True
            H = np.asarray(jacobians, dtype=np.float64)
            r = np.asarray(residuals, dtype=np.float64)
            try:
                delta, *_ = np.linalg.lstsq(H, -r, rcond=None)
            except np.linalg.LinAlgError:
                return matched_any
            delta[:3] = np.clip(delta[:3], -0.20, 0.20)
            delta[3:] = np.clip(delta[3:], -0.12, 0.12)
            self.p = self.p + delta[:3]
            self.R = orthonormalize(self.R @ exp_so3(delta[3:]))
            if float(np.linalg.norm(delta)) < 1e-4:
                break
        return matched_any

    def _refresh_velocity_locked(self) -> None:
        now = time.time()
        if self.last_scan_t is not None:
            dt = now - self.last_scan_t
            if 0.02 < dt < 0.6:
                measured = (self.p - self.last_scan_p) / dt
                self.v = 0.35 * self.v + 0.65 * measured
        self.last_scan_p = self.p.copy()
        self.last_scan_t = now


class FastLIO2Runner:
    def __init__(self, lidar) -> None:
        self.lidar = lidar
        self.lio = FastLIO2()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self) -> None:
        while self.running:
            imu_batch, scans = self.lidar.drain_lio_inputs()
            for timestamp_s, gyro, accel in imu_batch:
                self.lio.add_imu(timestamp_s, gyro, accel)
            # Keep the newest scan if the estimator is behind.
            if scans:
                self.lio.add_scan(scans[-1])
            time.sleep(0.002)

    def pose(self) -> dict:
        return self.lio.pose()

    def mapped_points_lio(self) -> np.ndarray:
        return self.lio.mapped_points_lio()

    def close(self) -> None:
        self.running = False
