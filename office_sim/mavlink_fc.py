"""Minimal Copter MAVLink facade for the office simulator."""

from __future__ import annotations

import math
import os
import time

os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from office_sim.vehicle import COPTER_MODES, MODE_NAMES, Vehicle

HOME_LAT = 32.0853
HOME_LON = 34.7818
HOME_ALT = 40.0


class OfficeFlightController:
    def __init__(self, url: str, vehicle: Vehicle):
        self.master = mavutil.mavlink_connection(url, source_system=1, source_component=1)
        self.v = vehicle
        self.t0 = time.time()

    def millis(self) -> int:
        return int((time.time() - self.t0) * 1000)

    def ack(self, command: int, result: int = mavlink.MAV_RESULT_ACCEPTED) -> None:
        self.master.mav.command_ack_send(command, result, 0, 0, 255, 190)

    def text(self, message: str) -> None:
        self.master.mav.statustext_send(mavlink.MAV_SEVERITY_INFO, message.encode("ascii")[:50], 0, 0)

    def set_mode(self, mode: int) -> bool:
        if mode not in MODE_NAMES:
            return False
        self.v.mode = mode
        if mode != COPTER_MODES["GUIDED"]:
            self.v.takeoff_alt = None
        self.text(f"Mode {MODE_NAMES[mode]}")
        return True

    def poll(self) -> None:
        while True:
            msg = self.master.recv_match(blocking=False)
            if msg is None:
                return
            kind = msg.get_type()
            if kind == "COMMAND_LONG":
                self._command_long(msg)
            elif kind == "SET_MODE":
                self.set_mode(int(msg.custom_mode))
            elif kind == "VISION_POSITION_ESTIMATE":
                # MAVLink vision pose is NED: x north, y east, z down.
                self.v.set_external_pose(east=msg.y, north=msg.x, up=-msg.z)
            elif kind == "SET_POSITION_TARGET_LOCAL_NED":
                self._set_position_target(msg)

    def _set_position_target(self, msg) -> None:
        mask = int(msg.type_mask)
        ignore_x = bool(mask & mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE)
        ignore_y = bool(mask & mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE)
        ignore_z = bool(mask & mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE)
        if not ignore_x:
            self.v.hold_y = float(msg.x)  # north
        if not ignore_y:
            self.v.hold_x = float(msg.y)  # east
        if not ignore_z and self.v.takeoff_alt is not None:
            self.v.takeoff_alt = max(0.6, -float(msg.z))

    def _command_long(self, msg) -> None:
        cmd = msg.command
        if cmd == mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if msg.param1 >= 0.5:
                self.v.armed = True
                self.text("Armed")
                self.ack(cmd)
            else:
                if self.v.airborne() and msg.param2 != 21196:
                    self.ack(cmd, mavlink.MAV_RESULT_FAILED)
                    return
                self.v.armed = False
                self.text("Disarmed")
                self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_DO_SET_MODE:
            if self.set_mode(int(msg.param2)):
                self.ack(cmd)
            else:
                self.ack(cmd, mavlink.MAV_RESULT_DENIED)
            return
        if cmd == mavlink.MAV_CMD_NAV_TAKEOFF:
            if not self.v.armed:
                self.ack(cmd, mavlink.MAV_RESULT_FAILED)
                self.text("Takeoff denied: not armed")
                return
            self.set_mode(COPTER_MODES["GUIDED"])
            self.v.takeoff_alt = max(0.6, float(msg.param7))
            self.text(f"Takeoff {self.v.takeoff_alt:.1f} m")
            self.ack(cmd)
            return
        if cmd == mavlink.MAV_CMD_NAV_LAND:
            self.set_mode(COPTER_MODES["LAND"])
            self.ack(cmd)
            return
        self.ack(cmd, mavlink.MAV_RESULT_UNSUPPORTED)

    def send_heartbeat(self) -> None:
        base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | mavlink.MAV_MODE_FLAG_STABILIZE_ENABLED
        if self.v.armed:
            base |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        if self.v.mode == COPTER_MODES["GUIDED"]:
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
        t = self.millis()
        # Position comes from FAST-LIO2 when it is enabled and healthy, otherwise noisy optical flow.
        nav_x, nav_y, nav_z = self.v.nav_pose()
        north, east, down = nav_y, nav_x, -nav_z
        vn, ve, vd = self.v.ned_velocity()
        hdg = int((math.degrees(self.v.yaw) % 360) * 100)
        self.master.mav.sys_status_send(0xFFFF, 0xFFFF, 0xFFFF, 250, int(self.v.battery_v * 1000), 800, int(self.v.battery_pct), 0, 0, 0, 0, 0, 0)
        self.master.mav.gps_raw_int_send(t * 1000, 0, 0, 0, 0, 0, 0, 0, hdg, 0)
        rel_alt = nav_z
        self.master.mav.global_position_int_send(
            t, 0, 0, int(rel_alt * 1000), int(rel_alt * 1000), int(vn * 100), int(ve * 100), int(vd * 100), hdg
        )
        self.master.mav.attitude_send(t, self.v.roll, self.v.pitch, self.v.yaw, 0, 0, self.v.yaw_rate)
        self.master.mav.local_position_ned_send(t, north, east, down, vn, ve, vd)
        flags = (
            mavlink.EKF_ATTITUDE
            | mavlink.EKF_VELOCITY_HORIZ
            | mavlink.EKF_VELOCITY_VERT
            | mavlink.EKF_POS_HORIZ_REL
            | mavlink.EKF_POS_VERT_ABS
            | mavlink.EKF_PRED_POS_HORIZ_REL
        )
        self.master.mav.ekf_status_report_send(flags, 0.3, 0.4, 0.2, 0.1, 0.1, 0.1)
