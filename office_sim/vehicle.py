"""Simple indoor copter used by the office simulator."""

from __future__ import annotations

import math
import random
import time
from dataclasses import dataclass, field


COPTER_MODES = {
    "STABILIZE": 0,
    "GUIDED": 4,
    "LOITER": 5,
    "LAND": 9,
}
MODE_NAMES = {v: k for k, v in COPTER_MODES.items()}

# Indoor navigation parameters. FAST-LIO2 is preferred; noisy optical flow is the fallback.
GPS_ENABLE = 0
FLOW_ENABLE = 1
FLOW_NOISE_MPS = 1.40
FLOW_BIAS_MPS = 0.50
FLOW_QUALITY = 18
FLOW_Z_NOISE_MPS = 0.55
DISTURB_ACCEL = 0.35
BODY_HALF_XY = 0.16
BODY_HALF_Z = 0.05
LIDAR_TOP = 0.12
GROUND_OBJECTS = {"floor", "landing_pad"}


@dataclass
class Vehicle:
    armed: bool = False
    mode: int = COPTER_MODES["STABILIZE"]
    x: float = 0.0  # east, metres
    y: float = 0.0  # north, metres
    z: float = 0.08  # up, metres
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0  # 0 = north
    yaw_rate: float = 0.0
    takeoff_alt: float | None = None
    battery_v: float = 16.2
    battery_pct: float = 97.0
    gps_enable: int = GPS_ENABLE
    flow_noise: float = FLOW_NOISE_MPS
    flow_bias_limit: float = FLOW_BIAS_MPS
    flow_quality: int = FLOW_QUALITY
    flow_vx: float = 0.0
    flow_vy: float = 0.0
    flow_bias_x: float = 0.0
    flow_bias_y: float = 0.0
    rng: random.Random = field(default_factory=random.Random)
    crashed: bool = False
    crash_object: str | None = None
    ax: float = 0.0
    ay: float = 0.0
    az: float = 0.0
    ext_x: float = 0.0
    ext_y: float = 0.0
    ext_z: float = 0.08
    ext_valid: bool = False
    ext_stamp: float = 0.0
    hold_x: float = 0.0
    hold_y: float = 0.0
    flow_enable: int = FLOW_ENABLE
    lio_enable: bool = True
    flow_x: float = 0.0
    flow_y: float = 0.0
    flow_z: float = 0.08
    flow_vz: float = 0.0
    using_flow: bool = False

    def airborne(self) -> bool:
        return self.z > 0.2

    def hovering(self) -> bool:
        _x, _y, nav_z = self.nav_pose()
        return (
            self.armed
            and self.takeoff_alt is not None
            and abs(nav_z - self.takeoff_alt) < 0.15
            and self.mode != COPTER_MODES["LAND"]
        )

    def step(self, dt: float) -> None:
        if not self.armed:
            self.vx = self.vy = 0.0
            self.flow_vx = self.flow_vy = 0.0
            self.roll = self.pitch = 0.0
            if self.z > 0.08:
                self.vz = -0.4
                self.z = max(0.08, self.z + self.vz * dt)
            else:
                self.z = 0.08
                self.vz = 0.0
            return

        target_z = self.z
        if self.takeoff_alt is not None:
            target_z = self.takeoff_alt
        elif self.mode == COPTER_MODES["LAND"]:
            target_z = 0.08

        self._update_nav_source()
        _nav_x, _nav_y, nav_z = self.nav_pose()

        climb = 0.4
        # Altitude comes from FAST-LIO2 when it is enabled and healthy, otherwise noisy optical flow.
        if self.hovering():
            pass
        elif nav_z < target_z - 0.02:
            self.vz = climb
        elif nav_z > target_z + 0.02:
            self.vz = -climb
        else:
            self.vz = 0.0

        prev_vx, prev_vy, prev_vz = self.vx, self.vy, self.vz
        if self.hovering():
            self._stabilize_with_nav(dt)
        else:
            self.vx = 0.0
            self.vy = 0.0
            self.roll = self.pitch = 0.0

        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z = max(0.08, self.z + self.vz * dt)
        self._update_optical_flow(dt)
        self.ax = (self.vx - prev_vx) / max(dt, 1e-3)
        self.ay = (self.vy - prev_vy) / max(dt, 1e-3)
        self.az = (self.vz - prev_vz) / max(dt, 1e-3)
        if self.mode == COPTER_MODES["LAND"] and self.z <= 0.09:
            self.armed = False
            self.takeoff_alt = None
            self.z = 0.08

        self.battery_pct = max(5.0, self.battery_pct - dt * 0.01)
        self.battery_v = 14.0 + 2.4 * (self.battery_pct / 100.0)

    def set_external_pose(self, east: float, north: float, up: float) -> None:
        self.ext_x = east
        self.ext_y = north
        self.ext_z = up
        self.ext_valid = True
        self.ext_stamp = time.time()

    def set_lio_enable(self, enabled: bool) -> None:
        self.lio_enable = bool(enabled)
        self._update_nav_source()

    def external_nav_fresh(self) -> bool:
        return self.ext_valid and (time.time() - self.ext_stamp) < 0.5

    def lio_usable(self) -> bool:
        return self.lio_enable and self.external_nav_fresh()

    def nav_pose(self) -> tuple[float, float, float]:
        if self.lio_usable():
            return self.ext_x, self.ext_y, self.ext_z
        return self.flow_x, self.flow_y, self.flow_z

    def pos_source(self) -> str:
        return "FAST-LIO2" if self.lio_usable() else "optical_flow"

    def _update_nav_source(self) -> None:
        use_flow = not self.lio_usable()
        if use_flow and not self.using_flow:
            if self.external_nav_fresh():
                self.flow_x, self.flow_y, self.flow_z = self.ext_x, self.ext_y, self.ext_z
            else:
                self.flow_x, self.flow_y, self.flow_z = self.x, self.y, max(0.08, self.z - 0.08)
        self.using_flow = use_flow

    def _update_optical_flow(self, dt: float) -> None:
        self.flow_bias_x = _clamp(
            self.flow_bias_x + self.rng.gauss(0.0, 0.08) * dt,
            -self.flow_bias_limit,
            self.flow_bias_limit,
        )
        self.flow_bias_y = _clamp(
            self.flow_bias_y + self.rng.gauss(0.0, 0.08) * dt,
            -self.flow_bias_limit,
            self.flow_bias_limit,
        )
        self.flow_vx = self.vx + self.flow_bias_x + self.rng.gauss(0.0, self.flow_noise)
        self.flow_vy = self.vy + self.flow_bias_y + self.rng.gauss(0.0, self.flow_noise)
        self.flow_vz = self.vz + self.rng.gauss(0.0, FLOW_Z_NOISE_MPS)
        if self.using_flow:
            self.flow_x += self.flow_vx * dt
            self.flow_y += self.flow_vy * dt
            self.flow_z = max(0.0, self.flow_z + self.flow_vz * dt)

    def _stabilize_with_nav(self, dt: float) -> None:
        nav_x, nav_y, nav_z = self.nav_pose()

        # Small indoor disturbance. GPS is unused. Optical flow is used only as the fallback pose.
        self.vx += self.rng.gauss(0.0, DISTURB_ACCEL) * dt
        self.vy += self.rng.gauss(0.0, DISTURB_ACCEL) * dt

        kp = 1.3
        self.vx = _clamp(kp * (self.hold_x - nav_x), -0.40, 0.40)
        self.vy = _clamp(kp * (self.hold_y - nav_y), -0.40, 0.40)
        if self.takeoff_alt is not None:
            self.vz = _clamp(1.4 * (self.takeoff_alt - nav_z), -0.4, 0.4)
        self.pitch = _clamp(-self.vx * 0.25, -0.28, 0.28)
        self.roll = _clamp(self.vy * 0.25, -0.28, 0.28)

    def imu_measurement(self) -> tuple[float, float, float, float, float, float]:
        # Livox specific force in g, body frame: x forward, y left, z up.
        sx, sy, sz = self.ax, self.ay, self.az + 9.81
        cy = math.cos(self.yaw)
        syaw = math.sin(self.yaw)
        # Inverse of body-to-world: world = body @ M, body = world @ M.T
        bx = sx * (-syaw) + sy * cy
        by = sx * (-cy) + sy * (-syaw)
        bz = sz
        return bx / 9.81, by / 9.81, bz / 9.81, 0.0, 0.0, self.yaw_rate

    def hit_object(self, boxes) -> str | None:
        if not self.airborne() or self.crashed:
            return None
        xmin = self.x - BODY_HALF_XY
        xmax = self.x + BODY_HALF_XY
        ymin = self.y - BODY_HALF_XY
        ymax = self.y + BODY_HALF_XY
        zmin = self.z - BODY_HALF_Z
        zmax = self.z + LIDAR_TOP
        for box in boxes:
            if box.name in GROUND_OBJECTS:
                continue
            if (
                xmin < box.xmax
                and xmax > box.xmin
                and ymin < box.ymax
                and ymax > box.ymin
                and zmin < box.zmax
                and zmax > box.zmin
            ):
                self.crashed = True
                self.crash_object = box.name
                self.armed = False
                self.vx = self.vy = self.vz = 0.0
                return box.name
        return None

    def ned(self) -> tuple[float, float, float]:
        return self.y, self.x, -self.z

    def ned_velocity(self) -> tuple[float, float, float]:
        return self.vy, self.vx, -self.vz

    def lidar_origin(self) -> tuple[float, float, float]:
        # Mid-360S sits just above the airframe.
        return self.x, self.y, self.z + 0.06

    def body_to_world_rotation(self):
        cy = math.cos(self.yaw)
        sy = math.sin(self.yaw)
        # yaw 0 faces north (+Y). Body x forward, y left, z up.
        return (
            (-sy, cy, 0.0),
            (-cy, -sy, 0.0),
            (0.0, 0.0, 1.0),
        )


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))
