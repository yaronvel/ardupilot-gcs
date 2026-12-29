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
MAX_MATCH_RESIDUAL_M = 0.40
MAX_SCAN_CORRECTION_M = 0.35
MAX_SCAN_STEP_M = 0.10
MAX_SCAN_ROT_RAD = 0.08
MAX_SPEED_M_S = 6.0
MAX_MEDIAN_RESIDUAL_M = 0.15
MAX_MATCH_FAILURES = 8
MAX_REACQUIRE_MOVE_M = 0.35
VELOCITY_CORRECTION_GAIN = 0.20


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
        self.last_scan_R = np.eye(3)
        self.last_acc = np.zeros(3)
        self.last_gyro = np.zeros(3)
        self.init_acc: list[np.ndarray] = []
        self.init_gyr: list[np.ndarray] = []
        self.lock = threading.Lock()
        self.updates = 0
        self.match_failures = 0
        self.last_matched = False
        self.mapping_voxels: dict[tuple[int, int, int], np.ndarray] = {}

    def pose(self) -> dict:
        with self.lock:
            yaw = math.atan2(self.R[1, 0], self.R[0, 0])
            return {
                "valid": self.initialized and self.map_ready and self.match_failures < MAX_MATCH_FAILURES,
                "x": float(self.p[0]),
                "y": float(self.p[1]),
                "z": float(self.p[2]),
                "vx": float(self.v[0]),
                "vy": float(self.v[1]),
                "vz": float(self.v[2]),
                "yaw": yaw,
                "updates": self.updates,
                "match_failures": self.match_failures,
                "last_matched": self.last_matched,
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
                self.last_scan_R = self.R.copy()
                self.last_scan_t = time.time()
                self.updates += 1
                return
            predicted_p = self.p.copy()
            predicted_R = self.R.copy()
            predicted_v = self.v.copy()
            accepted = self._accept_scan_locked(pts, predicted_p)
            reacquired = False
            imu_move = float(np.linalg.norm(predicted_p - self.last_scan_p))
            if not accepted and imu_move <= MAX_REACQUIRE_MOVE_M:
                # IMU says the drone barely moved, so the scan should still
                # fit the last pose the lidar agreed with.
                self.p = self.last_scan_p.copy()
                self.R = self.last_scan_R.copy()
                accepted = self._accept_scan_locked(pts, self.last_scan_p)
                reacquired = accepted
            self.last_matched = accepted
            if accepted:
                self.match_failures = 0
                world = (self.R @ pts.T).T + self.p
                self.map.insert(world[::2])
                self._insert_mapping_locked((self.R @ mapping_pts.T).T + self.p)
                if reacquired:
                    self._refresh_velocity_locked(self.last_scan_p.copy(), np.zeros(3))
                else:
                    self._refresh_velocity_locked(predicted_p, predicted_v)
            else:
                # Keep the IMU prediction so a manual move still advances.
                # If the IMU also says the drone is still, bleed velocity so
                # the next scan can lock again.
                self.match_failures += 1
                self.p = predicted_p
                self.R = predicted_R
                self.v = predicted_v
                if self._imu_still_locked():
                    self.v *= 0.3
                speed = float(np.linalg.norm(self.v))
                if speed > MAX_SPEED_M_S:
                    self.v *= MAX_SPEED_M_S / speed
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
        # Columns are the world axes in the body frame, so this matrix is
        # world-to-body. Propagation and point transforms need body-to-world.
        world_to_body = orthonormalize(np.column_stack((x_axis, y_axis, z_axis)))
        self.R = world_to_body.T
        self.g = np.array((0.0, 0.0, -norm))
        self.initialized = True
        self.last_imu_t = None

    def _propagate_locked(self, gyro: np.ndarray, acc: np.ndarray, dt: float) -> None:
        self.last_gyro = gyro
        self.last_acc = acc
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
                if abs(residual) > MAX_MATCH_RESIDUAL_M:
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
            delta[:3] = np.clip(delta[:3], -MAX_SCAN_STEP_M, MAX_SCAN_STEP_M)
            delta[3:] = np.clip(delta[3:], -MAX_SCAN_ROT_RAD, MAX_SCAN_ROT_RAD)
            self.p = self.p + delta[:3]
            self.R = orthonormalize(self.R @ exp_so3(delta[3:]))
            if float(np.linalg.norm(delta)) < 1e-4:
                break
        return matched_any

    def _match_quality_locked(self, points_body: np.ndarray) -> bool:
        world = (self.R @ points_body.T).T + self.p
        residuals: list[float] = []
        considered = 0
        for pw in world:
            plane = self.map.plane(pw)
            if plane is None:
                continue
            considered += 1
            normal, center = plane
            residual = abs(float(normal @ (pw - center)))
            if residual <= MAX_MATCH_RESIDUAL_M:
                residuals.append(residual)
        if len(residuals) < 25:
            return False
        if considered and len(residuals) < 0.35 * considered:
            return False
        return float(np.median(np.asarray(residuals))) <= MAX_MEDIAN_RESIDUAL_M

    def _accept_scan_locked(self, points_body: np.ndarray, predicted_p: np.ndarray) -> bool:
        if not self._update_locked(points_body):
            return False
        correction = float(np.linalg.norm(self.p - predicted_p))
        return correction <= MAX_SCAN_CORRECTION_M and self._match_quality_locked(points_body)

    def _refresh_velocity_locked(self, predicted_p: np.ndarray, predicted_v: np.ndarray) -> None:
        now = time.time()
        dt = 0.10 if self.last_scan_t is None else now - self.last_scan_t
        if dt < 0.02 or dt > 0.6:
            dt = 0.10
        # Apply only part of the lidar correction to velocity. Using the full
        # correction / dt turned a few centimetres of Z noise into metres/second.
        self.v = predicted_v + VELOCITY_CORRECTION_GAIN * (self.p - predicted_p) / dt
        speed = float(np.linalg.norm(self.v))
        if speed > MAX_SPEED_M_S:
            self.v *= MAX_SPEED_M_S / speed
        self.last_scan_p = self.p.copy()
        self.last_scan_R = self.R.copy()
        self.last_scan_t = now

    def _imu_still_locked(self) -> bool:
        gyro_norm = float(np.linalg.norm(self.last_gyro - self.bg))
        acc_norm = float(np.linalg.norm(self.last_acc))
        gravity = float(np.linalg.norm(self.g))
        return gyro_norm <= 0.08 and abs(acc_norm - gravity) <= 0.8


class FastLIO2Runner:
    def __init__(self, lidar, mount_R: np.ndarray | None = None) -> None:
        self.lidar = lidar
        self.mount_R = np.eye(3) if mount_R is None else np.asarray(mount_R, dtype=np.float64)
        self.lio = FastLIO2()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self) -> None:
        while self.running:
            imu_batch, scans = self.lidar.drain_lio_inputs()
            for timestamp_s, gyro, accel in imu_batch:
                gyro_body = self.mount_R @ np.asarray(gyro, dtype=np.float64)
                accel_body = self.mount_R @ np.asarray(accel, dtype=np.float64)
                self.lio.add_imu(timestamp_s, tuple(gyro_body), tuple(accel_body))
            # Keep the newest scan if the estimator is behind.
            if scans:
                points = np.asarray(scans[-1], dtype=np.float64)
                if points.size:
                    points = (self.mount_R @ points.reshape(-1, 3).T).T
                self.lio.add_scan(points)
            time.sleep(0.002)

    def pose(self) -> dict:
        return self.lio.pose()

    def mapped_points_lio(self) -> np.ndarray:
        return self.lio.mapped_points_lio()

    def close(self) -> None:
        self.running = False
