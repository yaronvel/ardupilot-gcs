#!/usr/bin/env python3
"""Lightweight ArduCopter MAVLink simulator.

This is not a replacement for ArduPilot SITL. It speaks enough of the
Copter MAVLink dialect for the GCS UI: heartbeat, telemetry, arming,
modes, takeoff, guided motion, RTL, land, missions, and parameters.

Point the relay at a real vehicle or official SITL with:
    python relay/relay.py --master tcp:127.0.0.1:5760
"""

from __future__ import annotations

import argparse
import math
import os
import time
from dataclasses import dataclass, field

os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink


COPTER_MODES = {
    "STABILIZE": 0,
    "ACRO": 1,
    "ALT_HOLD": 2,
    "AUTO": 3,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "CIRCLE": 7,
    "LAND": 9,
    "DRIFT": 11,
    "SPORT": 13,
    "POSHOLD": 16,
    "BRAKE": 17,
    "GUIDED_NOGPS": 20,
    "SMART_RTL": 21,
    "FLOWHOLD": 22,
}
MODE_NAMES = {v: k for k, v in COPTER_MODES.items()}

HOME_LAT = 32.0853
HOME_LON = 34.7818
HOME_ALT = 40.0  # AMSL metres
EARTH_M = 111320.0


def wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


def latlon_to_ne(lat: float, lon: float, home_lat: float, home_lon: float) -> tuple[float, float]:
    north = (lat - home_lat) * EARTH_M
    east = (lon - home_lon) * EARTH_M * math.cos(math.radians(home_lat))
    return north, east


def ne_to_latlon(north: float, east: float, home_lat: float, home_lon: float) -> tuple[float, float]:
    lat = home_lat + north / EARTH_M
    lon = home_lon + east / (EARTH_M * math.cos(math.radians(home_lat)))
    return lat, lon


@dataclass
class MissionItem:
    seq: int
    command: int
    frame: int
    current: int
    autocontinue: int
    param1: float
    param2: float
    param3: float
    param4: float
    x: int
    y: int
    z: float


@dataclass
class Vehicle:
    armed: bool = False
    mode: int = COPTER_MODES["STABILIZE"]
    north: float = 0.0
    east: float = 0.0
    alt_rel: float = 0.0
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    yaw_rate: float = 0.0
    battery_v: float = 16.4
    battery_pct: float = 96.0
    home_lat: float = HOME_LAT
    home_lon: float = HOME_LON
    home_alt: float = HOME_ALT
    guided_n: float | None = None
    guided_e: float | None = None
    guided_alt: float | None = None
    guided_vn: float | None = None
    guided_ve: float | None = None
    guided_vd: float | None = None
    takeoff_alt: float | None = None
    speed: float = 5.0
    mission: list[MissionItem] = field(default_factory=list)
    mission_seq: int = 0
    mission_upload_expected: int = 0
    mission_uploading: bool = False
    params: dict[str, float] = field(
        default_factory=lambda: {
            "FRAME_CLASS": 1,
            "GUID_TIMEOUT": 3.0,
            "WPNAV_SPEED": 500.0,
            "RTL_ALT": 1500.0,
            "LAND_SPEED": 50.0,
            "BATT_CAPACITY": 5000.0,
            "FS_GCS_ENABLE": 0.0,
            "ARMING_CHECK": 1.0,
            "PILOT_SPEED_UP": 250.0,
        }
    )
    last_gcs_hb: float = field(default_factory=time.time)
    boot_ms: int = field(default_factory=lambda: int(time.time() * 1000))

    def latlon(self) -> tuple[float, float]:
        return ne_to_latlon(self.north, self.east, self.home_lat, self.home_lon)

    def airborne(self) -> bool:
        return self.alt_rel > 0.3


class CopterSim:
    def __init__(self, url: str):
        self.url = url
        self.master = mavutil.mavlink_connection(
            url,
            source_system=1,
            source_component=1,
        )
        self.v = Vehicle()
        self.t0 = time.time()
        self.last_tx = 0.0

    def millis(self) -> int:
        return int((time.time() - self.t0) * 1000)

    def send_heartbeat(self) -> None:
        base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavlink.MAV_MODE_FLAG_STABILIZE_ENABLED
        if self.v.armed:
            base |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        if self.v.mode in (COPTER_MODES["GUIDED"], COPTER_MODES["AUTO"], COPTER_MODES["RTL"], COPTER_MODES["LAND"]):
            base |= mavlink.MAV_MODE_FLAG_GUIDED_ENABLED
        status = mavlink.MAV_STATE_ACTIVE if self.v.armed else mavlink.MAV_STATE_STANDBY
        self.master.mav.heartbeat_send(
            mavlink.MAV_TYPE_QUADROTOR,
            mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            base,
            self.v.mode,
            status,
        )

    def send_telemetry(self) -> None:
        lat, lon = self.v.latlon()
        t = self.millis()
        vx = int(self.v.vn * 100)
        vy = int(self.v.ve * 100)
        vz = int(self.v.vd * 100)
        hdg = int((math.degrees(self.v.yaw) % 360) * 100)
        self.master.mav.sys_status_send(
            0xFFFF,
            0xFFFF,
            0xFFFF,
            250,
            int(self.v.battery_v * 1000),
            int(8.0 * 100),
            int(self.v.battery_pct),
            0,
            0,
            0,
            0,
            0,
            0,
        )
        self.master.mav.gps_raw_int_send(
            t * 1000,
            3,
            int(lat * 1e7),
            int(lon * 1e7),
            int((self.v.home_alt + self.v.alt_rel) * 1000),
            80,
            120,
            int(math.hypot(self.v.vn, self.v.ve) * 100),
            hdg,
            14,
        )
        self.master.mav.attitude_send(t, self.v.roll, self.v.pitch, self.v.yaw, 0, 0, self.v.yaw_rate)
        self.master.mav.global_position_int_send(
            t,
            int(lat * 1e7),
            int(lon * 1e7),
            int((self.v.home_alt + self.v.alt_rel) * 1000),
            int(self.v.alt_rel * 1000),
            vx,
            vy,
            vz,
            hdg,
        )
        self.master.mav.local_position_ned_send(t, self.v.north, self.v.east, -self.v.alt_rel, self.v.vn, self.v.ve, self.v.vd)
        gs = math.hypot(self.v.vn, self.v.ve)
        self.master.mav.vfr_hud_send(gs, gs, int(math.degrees(self.v.yaw) % 360), 50 if self.v.armed else 0, self.v.home_alt + self.v.alt_rel, -self.v.vd)
        self.master.mav.home_position_send(
            int(self.v.home_lat * 1e7),
            int(self.v.home_lon * 1e7),
            int(self.v.home_alt * 1000),
            0,
            0,
            0,
            [1, 0, 0, 0],
            0,
            0,
            0,
            t * 1000,
        )
        flags = (
            mavlink.EKF_ATTITUDE
            | mavlink.EKF_VELOCITY_HORIZ
            | mavlink.EKF_VELOCITY_VERT
            | mavlink.EKF_POS_HORIZ_REL
            | mavlink.EKF_POS_HORIZ_ABS
            | mavlink.EKF_POS_VERT_ABS
            | mavlink.EKF_PRED_POS_HORIZ_REL
            | mavlink.EKF_PRED_POS_HORIZ_ABS
        )
        self.master.mav.ekf_status_report_send(flags, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1)
        self.master.mav.mission_current_send(self.v.mission_seq)

    def ack(self, command: int, result: int = mavlink.MAV_RESULT_ACCEPTED) -> None:
        self.master.mav.command_ack_send(command, result, 0, 0, 255, 190)

    def text(self, message: str, severity: int = mavlink.MAV_SEVERITY_INFO) -> None:
        self.master.mav.statustext_send(severity, message.encode("ascii", "replace")[:50], 0, 0)

    def set_mode(self, mode: int) -> bool:
        if mode not in MODE_NAMES:
            return False
        self.v.mode = mode
        self.v.guided_vn = self.v.guided_ve = self.v.guided_vd = None
        if mode != COPTER_MODES["GUIDED"]:
            self.v.guided_n = self.v.guided_e = self.v.guided_alt = None
            self.v.takeoff_alt = None
        self.text(f"Mode {MODE_NAMES[mode]}")
        return True

    def handle_command_long(self, msg) -> None:
        cmd = msg.command
        if cmd == mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            want_arm = msg.param1 >= 0.5
            if want_arm:
                self.v.armed = True
                self.v.home_lat, self.v.home_lon = self.v.latlon()
                self.v.home_alt = HOME_ALT
                self.text("Armed")
            else:
                if self.v.airborne() and msg.param2 != 21196:
                    self.ack(cmd, mavlink.MAV_RESULT_FAILED)
                    self.text("Disarm denied: airborne", mavlink.MAV_SEVERITY_WARNING)
                    return
                self.v.armed = False
                self.v.vn = self.v.ve = self.v.vd = 0
                self.text("Disarmed")
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_DO_SET_MODE:
            mode = int(msg.param2)
            if self.set_mode(mode):
                self.ack(cmd)
            else:
                self.ack(cmd, mavlink.MAV_RESULT_DENIED)
            return
        if cmd == mavlink.MAV_CMD_NAV_TAKEOFF:
            if not self.v.armed:
                self.ack(cmd, mavlink.MAV_RESULT_FAILED)
                self.text("Takeoff denied: not armed", mavlink.MAV_SEVERITY_WARNING)
                return
            self.set_mode(COPTER_MODES["GUIDED"])
            self.v.takeoff_alt = max(1.0, float(msg.param7))
            self.v.guided_alt = self.v.takeoff_alt
            self.text(f"Takeoff {self.v.takeoff_alt:.1f} m")
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_NAV_LAND:
            self.set_mode(COPTER_MODES["LAND"])
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
            self.set_mode(COPTER_MODES["RTL"])
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_NAV_LOITER_UNLIM:
            self.set_mode(COPTER_MODES["LOITER"])
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_CONDITION_YAW:
            heading = math.radians(msg.param1)
            if msg.param4:
                self.v.yaw = wrap_pi(self.v.yaw + heading)
            else:
                self.v.yaw = wrap_pi(heading)
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_DO_CHANGE_SPEED:
            if msg.param2 > 0:
                self.v.speed = float(msg.param2)
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_DO_SET_HOME:
            if msg.param1:
                self.v.home_lat, self.v.home_lon = self.v.latlon()
            else:
                self.v.home_lat = msg.param5
                self.v.home_lon = msg.param6
            self.text("Home set")
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_MISSION_START:
            if not self.v.mission:
                self.ack(cmd, mavlink.MAV_RESULT_FAILED)
                return
            if not self.v.armed:
                self.ack(cmd, mavlink.MAV_RESULT_FAILED)
                self.text("Mission denied: not armed", mavlink.MAV_SEVERITY_WARNING)
                return
            self.set_mode(COPTER_MODES["AUTO"])
            self.v.mission_seq = 0
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_DO_REPOSITION:
            self.set_mode(COPTER_MODES["GUIDED"])
            lat = msg.param5
            lon = msg.param6
            alt = msg.param7 if msg.param7 else self.v.alt_rel
            self.v.guided_n, self.v.guided_e = latlon_to_ne(lat, lon, self.v.home_lat, self.v.home_lon)
            self.v.guided_alt = alt
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
            self.ack(cmd)
            self.text("Reboot requested (sim stays up)")
            self.v.armed = False
            self.v.mode = COPTER_MODES["STABILIZE"]
            return
        if cmd == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL:
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_REQUEST_MESSAGE:
            self.ack(cmd)
            return
        self.ack(cmd, mavlink.MAV_RESULT_UNSUPPORTED)

    def handle_command_int(self, msg) -> None:
        if msg.command == mavlink.MAV_CMD_DO_REPOSITION:
            self.set_mode(COPTER_MODES["GUIDED"])
            lat = msg.x / 1e7
            lon = msg.y / 1e7
            self.v.guided_n, self.v.guided_e = latlon_to_ne(lat, lon, self.v.home_lat, self.v.home_lon)
            self.v.guided_alt = msg.z if msg.z else self.v.alt_rel
            self.ack(msg.command)
            return
        self.ack(msg.command, mavlink.MAV_RESULT_UNSUPPORTED)

    def handle_global_setpoint(self, msg) -> None:
        self.v.guided_n, self.v.guided_e = latlon_to_ne(msg.lat_int / 1e7, msg.lon_int / 1e7, self.v.home_lat, self.v.home_lon)
        self.v.guided_alt = msg.alt
        self.v.guided_vn = self.v.guided_ve = self.v.guided_vd = None

    def handle_local_setpoint(self, msg) -> None:
        mask = msg.type_mask
        use_pos = (mask & 0b0000000000000111) != 0b0000000000000111
        use_vel = (mask & 0b0000000000111000) != 0b0000000000111000
        if msg.coordinate_frame == mavlink.MAV_FRAME_BODY_NED and use_vel:
            c, s = math.cos(self.v.yaw), math.sin(self.v.yaw)
            self.v.guided_vn = c * msg.vx - s * msg.vy
            self.v.guided_ve = s * msg.vx + c * msg.vy
            self.v.guided_vd = msg.vz
            self.v.guided_n = self.v.guided_e = None
        elif use_pos:
            self.v.guided_n, self.v.guided_e, self.v.guided_alt = msg.x, msg.y, -msg.z
            self.v.guided_vn = self.v.guided_ve = self.v.guided_vd = None
        elif use_vel:
            self.v.guided_vn, self.v.guided_ve, self.v.guided_vd = msg.vx, msg.vy, msg.vz
            self.v.guided_n = self.v.guided_e = None

    def send_mission_item(self, seq: int) -> None:
        if seq < 0 or seq >= len(self.v.mission):
            return
        item = self.v.mission[seq]
        self.master.mav.mission_item_int_send(
            self.master.target_system or 255,
            self.master.target_component or 190,
            item.seq,
            item.frame,
            item.command,
            item.current,
            item.autocontinue,
            item.param1,
            item.param2,
            item.param3,
            item.param4,
            item.x,
            item.y,
            item.z,
            mavlink.MAV_MISSION_TYPE_MISSION,
        )

    def handle(self, msg) -> None:
        t = msg.get_type()
        if t == "HEARTBEAT":
            self.v.last_gcs_hb = time.time()
            return
        if t == "COMMAND_LONG":
            self.handle_command_long(msg)
            return
        if t == "COMMAND_INT":
            self.handle_command_int(msg)
            return
        if t == "SET_MODE":
            self.set_mode(int(msg.custom_mode))
            return
        if t == "SET_POSITION_TARGET_GLOBAL_INT":
            self.handle_global_setpoint(msg)
            return
        if t == "SET_POSITION_TARGET_LOCAL_NED":
            self.handle_local_setpoint(msg)
            return
        if t == "MISSION_COUNT":
            self.v.mission = []
            self.v.mission_upload_expected = int(msg.count)
            self.v.mission_uploading = True
            if msg.count == 0:
                self.v.mission_uploading = False
                self.master.mav.mission_ack_send(255, 190, mavlink.MAV_MISSION_ACCEPTED)
            else:
                self.master.mav.mission_request_int_send(255, 190, 0)
            return
        if t == "MISSION_ITEM_INT":
            item = MissionItem(
                seq=msg.seq,
                command=msg.command,
                frame=msg.frame,
                current=msg.current,
                autocontinue=msg.autocontinue,
                param1=msg.param1,
                param2=msg.param2,
                param3=msg.param3,
                param4=msg.param4,
                x=msg.x,
                y=msg.y,
                z=msg.z,
            )
            if msg.seq == len(self.v.mission):
                self.v.mission.append(item)
            elif 0 <= msg.seq < len(self.v.mission):
                self.v.mission[msg.seq] = item
            nxt = msg.seq + 1
            if nxt < self.v.mission_upload_expected:
                self.master.mav.mission_request_int_send(255, 190, nxt)
            else:
                self.v.mission_uploading = False
                self.master.mav.mission_ack_send(255, 190, mavlink.MAV_MISSION_ACCEPTED)
                self.text(f"Mission stored ({len(self.v.mission)} items)")
            return
        if t == "MISSION_REQUEST_LIST":
            self.master.mav.mission_count_send(255, 190, len(self.v.mission))
            return
        if t in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
            self.send_mission_item(int(msg.seq))
            return
        if t == "MISSION_CLEAR_ALL":
            self.v.mission = []
            self.master.mav.mission_ack_send(255, 190, mavlink.MAV_MISSION_ACCEPTED)
            return
        if t == "MISSION_SET_CURRENT":
            self.v.mission_seq = int(msg.seq)
            return
        if t == "PARAM_REQUEST_LIST":
            items = list(self.v.params.items())
            for i, (name, value) in enumerate(items):
                self.master.mav.param_value_send(name.encode("ascii"), float(value), mavlink.MAV_PARAM_TYPE_REAL32, len(items), i)
            return
        if t == "PARAM_REQUEST_READ":
            name = msg.param_id.split("\x00", 1)[0]
            if name in self.v.params:
                idx = list(self.v.params).index(name)
                self.master.mav.param_value_send(name.encode("ascii"), float(self.v.params[name]), mavlink.MAV_PARAM_TYPE_REAL32, len(self.v.params), idx)
            return
        if t == "PARAM_SET":
            name = msg.param_id.split("\x00", 1)[0]
            self.v.params[name] = float(msg.param_value)
            idx = list(self.v.params).index(name)
            self.master.mav.param_value_send(name.encode("ascii"), float(self.v.params[name]), mavlink.MAV_PARAM_TYPE_REAL32, len(self.v.params), idx)
            return
        if t == "REQUEST_DATA_STREAM":
            return

    def step(self, dt: float) -> None:
        v = self.v
        if v.armed:
            v.battery_pct = max(5.0, v.battery_pct - dt * 0.01)
            v.battery_v = 14.0 + 2.4 * (v.battery_pct / 100.0)

        target_n, target_e, target_alt = v.north, v.east, v.alt_rel
        hold = True

        if not v.armed:
            v.vn = v.ve = 0
            if v.alt_rel > 0:
                v.vd = 1.5
                v.alt_rel = max(0.0, v.alt_rel - 1.5 * dt)
            else:
                v.vd = 0
            v.roll *= 0.8
            v.pitch *= 0.8
            return

        if v.takeoff_alt is not None:
            target_alt = v.takeoff_alt
            hold = False
            if v.alt_rel >= v.takeoff_alt - 0.15:
                v.takeoff_alt = None
                v.guided_n, v.guided_e, v.guided_alt = v.north, v.east, v.alt_rel
                self.text("Takeoff complete")

        if v.mode == COPTER_MODES["LAND"]:
            target_alt = 0.0
            hold = False
            if v.alt_rel <= 0.05:
                v.armed = False
                v.alt_rel = 0
                v.vn = v.ve = v.vd = 0
                self.text("Landed")
                return
        elif v.mode == COPTER_MODES["RTL"]:
            rtl_alt = max(v.params.get("RTL_ALT", 1500) / 100.0, 5.0)
            home_n, home_e = 0.0, 0.0
            dist_home = math.hypot(v.north - home_n, v.east - home_e)
            if dist_home > 0.6:
                target_n, target_e, target_alt = home_n, home_e, max(v.alt_rel, rtl_alt)
            else:
                target_n, target_e, target_alt = home_n, home_e, 0.0
                if v.alt_rel <= 0.05:
                    v.armed = False
                    v.alt_rel = 0
                    self.text("RTL complete")
                    return
            hold = False
        elif v.mode == COPTER_MODES["AUTO"] and v.mission:
            item = v.mission[min(v.mission_seq, len(v.mission) - 1)]
            if item.command == mavlink.MAV_CMD_NAV_TAKEOFF:
                target_alt = item.z or 5.0
                hold = False
                if v.alt_rel >= target_alt - 0.2:
                    v.mission_seq = min(v.mission_seq + 1, len(v.mission) - 1)
            elif item.command == mavlink.MAV_CMD_NAV_LAND:
                target_alt = 0
                hold = False
                if v.alt_rel <= 0.05:
                    v.armed = False
                    self.text("Mission land complete")
                    return
            elif item.command == mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                v.mode = COPTER_MODES["RTL"]
            else:
                lat, lon = item.x / 1e7, item.y / 1e7
                target_n, target_e = latlon_to_ne(lat, lon, v.home_lat, v.home_lon)
                target_alt = item.z if item.z else v.alt_rel
                hold = False
                if math.hypot(v.north - target_n, v.east - target_e) < 0.8 and abs(v.alt_rel - target_alt) < 0.4:
                    if v.mission_seq < len(v.mission) - 1:
                        v.mission_seq += 1
        elif v.mode == COPTER_MODES["GUIDED"]:
            if v.guided_vn is not None:
                v.vn = v.guided_vn
                v.ve = v.guided_ve or 0.0
                v.vd = v.guided_vd or 0.0
                v.north += v.vn * dt
                v.east += v.ve * dt
                v.alt_rel = max(0.0, v.alt_rel - v.vd * dt)
                v.yaw = wrap_pi(v.yaw + v.yaw_rate * dt)
                speed = math.hypot(v.vn, v.ve)
                v.pitch = -min(0.25, speed * 0.04)
                v.roll = 0
                return
            if v.guided_n is not None:
                target_n, target_e = v.guided_n, v.guided_e
                target_alt = v.guided_alt if v.guided_alt is not None else v.alt_rel
                hold = False
            elif v.takeoff_alt is None:
                target_alt = v.alt_rel if v.airborne() else 0
        elif v.mode in (COPTER_MODES["LOITER"], COPTER_MODES["POSHOLD"], COPTER_MODES["BRAKE"], COPTER_MODES["ALT_HOLD"]):
            target_alt = v.alt_rel if v.airborne() else 0.0

        if hold and v.mode not in (COPTER_MODES["GUIDED"],):
            target_n, target_e = v.north, v.east

        dn, de = target_n - v.north, target_e - v.east
        dist = math.hypot(dn, de)
        cruise = max(0.4, v.speed)
        if dist > 0.05:
            step = min(dist, cruise * dt)
            v.north += dn / dist * step
            v.east += de / dist * step
            v.vn = dn / dist * cruise
            v.ve = de / dist * cruise
            desired_yaw = math.atan2(de, dn)
            v.yaw = wrap_pi(v.yaw + max(-1.2, min(1.2, wrap_pi(desired_yaw - v.yaw))) * dt * 2)
        else:
            v.vn *= 0.6
            v.ve *= 0.6

        climb = 2.0 if target_alt > v.alt_rel else 1.2
        if abs(target_alt - v.alt_rel) > 0.05:
            direction = 1 if target_alt > v.alt_rel else -1
            v.alt_rel = max(0.0, v.alt_rel + direction * min(abs(target_alt - v.alt_rel), climb * dt))
            v.vd = -direction * climb
        else:
            v.vd = 0
            v.alt_rel = max(0.0, target_alt)

        speed = math.hypot(v.vn, v.ve)
        v.pitch = -min(0.3, speed * 0.05)
        v.roll = 0.0

    def run(self) -> None:
        print(f"[sim] ArduCopter simulator on {self.url}", flush=True)
        last = time.time()
        last_hb = 0.0
        last_tel = 0.0
        while True:
            now = time.time()
            dt = min(0.1, now - last)
            last = now
            while True:
                msg = self.master.recv_match(blocking=False)
                if msg is None:
                    break
                if msg.get_type() != "BAD_DATA":
                    self.handle(msg)
            self.step(dt)
            if now - last_hb >= 1.0:
                self.send_heartbeat()
                last_hb = now
            if now - last_tel >= 0.1:
                self.send_telemetry()
                last_tel = now
            time.sleep(0.01)


def main() -> None:
    parser = argparse.ArgumentParser(description="ArduCopter MAVLink simulator")
    parser.add_argument("--url", default="tcpin:0.0.0.0:5760")
    args = parser.parse_args()
    CopterSim(args.url).run()


if __name__ == "__main__":
    main()
