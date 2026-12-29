#!/usr/bin/env python3
"""Calibrate page for the Mid-360S mount and lidar distance.

Hold the drone level and still to measure tilt. For distance, click Start,
move the drone, then click End. The page reports the XYZ change and the
distance between those two points.
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from drone.mount import (
    DEFAULT_MOUNT_PITCH_DEG,
    DEFAULT_MOUNT_ROLL_DEG,
    DEFAULT_MOUNT_YAW_DEG,
    mount_rotation,
    tilt_from_accel,
    tilt_from_fc_accel,
)
from livox.protocol import DEV_TYPE_MID360S

MEASURE_SECONDS = 3.0
MAX_GYRO_RAD_S = 0.08
MIN_ACCEL_G = 0.85
MAX_ACCEL_G = 1.15
MAX_ANGLE_STD_DEG = 0.40
OFFICIAL_LIO_CONTAINER = "official-fastlio"
OFFICIAL_LIO_RESTART = ["sudo", "-n", "/usr/bin/docker", "restart", OFFICIAL_LIO_CONTAINER]
OFFICIAL_LIO_READY_SECONDS = 45.0

PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>Calibrate</title>
  <style>
    :root { --bg:#10141a; --panel:#18202a; --line:#2b3848; --text:#e7eef6; --muted:#8ea0b5; --cyan:#3ec6d8; --green:#3dcc8a; --amber:#e0b14a; --red:#e15b5b; }
    * { box-sizing: border-box; }
    body { margin: 0; background: var(--bg); color: var(--text); font: 15px/1.45 "Segoe UI", sans-serif; }
    main { max-width: 920px; margin: 0 auto; padding: 20px 16px 32px; }
    h1 { margin: 0 0 6px; font-size: 22px; }
    h2 { margin: 0 0 8px; font-size: 14px; letter-spacing: 0.06em; text-transform: uppercase; color: var(--muted); }
    p { color: var(--muted); }
    .panel { background: var(--panel); border: 1px solid var(--line); border-radius: 10px; padding: 14px; margin-top: 14px; }
    .pills { display: flex; gap: 8px; flex-wrap: wrap; margin: 12px 0; }
    .pill { padding: 4px 8px; border-radius: 999px; background: #223041; color: var(--muted); font-size: 12px; }
    .pill.ok { background: #163528; color: var(--green); }
    .pill.bad { background: #3a1c1c; color: var(--red); }
    .pill.warn { background: #3a2e14; color: var(--amber); }
    .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
    .grid3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 10px; }
    .card { background: #121922; border-radius: 8px; padding: 10px; }
    .card span { display: block; color: var(--muted); font-size: 12px; }
    .card b { font-size: 26px; font-variant-numeric: tabular-nums; }
    .row { display: flex; gap: 8px; flex-wrap: wrap; margin: 10px 0; }
    button { background: #1f8f6a; color: white; border: 0; border-radius: 6px; padding: 10px 14px; font-weight: 700; cursor: pointer; }
    button.secondary { background: #1d4f78; }
    button:disabled { opacity: 0.5; cursor: default; }
    code { color: var(--cyan); }
    #tiltResult, #distResult { white-space: pre-wrap; }
  </style>
</head>
<body>
  <main>
    <h1>Calibrate</h1>
    <p>Engines stay off. Tilt uses the lidar IMU while the drone is level and still. Distance uses the lidar pose between Start and End.</p>
    <div class="pills">
      <span class="pill" id="pillImu">WAITING FOR IMU</span>
      <span class="pill" id="pillFcImu">WAITING FOR FC IMU</span>
      <span class="pill" id="pillStill">STILL —</span>
      <span class="pill" id="pillPose">WAITING FOR POSE</span>
    </div>

    <section class="panel">
      <h2>IMU acceleration</h2>
      <p>Lidar values are in the lidar frame, in g. Flight-controller values are RAW_IMU in the body frame: X forward, Y right, Z down, also in g.</p>
      <div class="grid">
        <div>
          <h2>Lidar IMU</h2>
          <div class="grid3">
            <div class="card"><span>X (g)</span><b id="lidarAx">—</b></div>
            <div class="card"><span>Y (g)</span><b id="lidarAy">—</b></div>
            <div class="card"><span>Z (g)</span><b id="lidarAz">—</b></div>
          </div>
        </div>
        <div>
          <h2>FC IMU</h2>
          <div class="grid3">
            <div class="card"><span>X (g)</span><b id="fcAx">—</b></div>
            <div class="card"><span>Y (g)</span><b id="fcAy">—</b></div>
            <div class="card"><span>Z (g)</span><b id="fcAz">—</b></div>
          </div>
        </div>
      </div>
    </section>

    <section class="panel">
      <h2>Heading</h2>
      <p>X is forward along the nose, Y is left. FAST-LIO locks that nose direction when it starts. Hold the drone still, then restart to lock X to the current nose.</p>
      <div class="row">
        <button id="btnRestart" class="secondary" type="button">Restart FAST-LIO</button>
      </div>
      <p id="restartHint">Restart FAST-LIO to reset the nose direction.</p>
    </section>

    <section class="panel">
      <h2>Tilt</h2>
      <p>Hold the drone level and still, then measure. Lidar X tilt is pitch: positive lifts the lidar +X axis. Lidar Y tilt is roll: positive lifts the lidar left side. FC accel pitch and roll are gravity angles from RAW_IMU. MAVLink ATTITUDE pitch and roll are the flight controller values in degrees, with no sign change.</p>
      <div class="grid">
        <div class="card"><span>Lidar X tilt, pitch</span><b id="livePitch">—</b></div>
        <div class="card"><span>Lidar Y tilt, roll</span><b id="liveRoll">—</b></div>
      </div>
      <div class="grid">
        <div class="card"><span>FC accel pitch</span><b id="fcPitch">—</b></div>
        <div class="card"><span>FC accel roll</span><b id="fcRoll">—</b></div>
      </div>
      <div class="grid">
        <div class="card"><span>MAVLink ATTITUDE pitch</span><b id="attPitch">—</b></div>
        <div class="card"><span>MAVLink ATTITUDE roll</span><b id="attRoll">—</b></div>
      </div>
      <div class="row">
        <button id="btnTilt" type="button">Measure tilt</button>
      </div>
      <p id="tiltHint">The drone must stay still for 3 seconds.</p>
      <div class="grid">
        <div class="card"><span>Measured X tilt, pitch</span><b id="measPitch">—</b></div>
        <div class="card"><span>Measured Y tilt, roll</span><b id="measRoll">—</b></div>
      </div>
      <p id="tiltResult">No tilt measurement yet.</p>
    </section>

    <section class="panel">
      <h2>Distance</h2>
      <p>Click Start to zero the live X, Y, and Z. Move the drone, then click End. Position is in the drone frame: X forward, Y left, Z up.</p>
      <div class="grid3">
        <div class="card"><span>Live X (m)</span><b id="liveX">—</b></div>
        <div class="card"><span>Live Y (m)</span><b id="liveY">—</b></div>
        <div class="card"><span>Live Z (m)</span><b id="liveZ">—</b></div>
      </div>
      <div class="row">
        <button id="btnStart" class="secondary" type="button">Start</button>
        <button id="btnEnd" type="button">End</button>
      </div>
      <p id="distHint">Wait until the pose is valid, then click Start.</p>
      <div class="grid3">
        <div class="card"><span>ΔX (m)</span><b id="dx">—</b></div>
        <div class="card"><span>ΔY (m)</span><b id="dy">—</b></div>
        <div class="card"><span>ΔZ (m)</span><b id="dz">—</b></div>
      </div>
      <div class="grid">
        <div class="card"><span>Distance (m)</span><b id="distance">—</b></div>
        <div class="card"><span>Horizontal distance (m)</span><b id="horizontal">—</b></div>
      </div>
      <p id="distResult">No distance measurement yet.</p>
    </section>
  </main>
  <script>
    function fmtDeg(value) {
      return `${value >= 0 ? "+" : ""}${value.toFixed(2)}°`;
    }
    function fmtM(value) {
      return value.toFixed(3);
    }
    function fmtG(value) {
      return `${value >= 0 ? "+" : ""}${value.toFixed(3)}`;
    }

    let wasRestarting = false;

    async function refresh() {
      const response = await fetch("/api/live");
      const data = await response.json();
      const imu = document.getElementById("pillImu");
      const fcImu = document.getElementById("pillFcImu");
      const still = document.getElementById("pillStill");
      const posePill = document.getElementById("pillPose");
      const restart = data.restart || {};
      const btnRestart = document.getElementById("btnRestart");
      const btnStart = document.getElementById("btnStart");
      const btnEnd = document.getElementById("btnEnd");
      if (restart.restarting) {
        wasRestarting = true;
        btnRestart.disabled = true;
        btnStart.disabled = true;
        btnEnd.disabled = true;
        document.getElementById("restartHint").textContent = "Restarting FAST-LIO. Hold the drone still.";
      } else if (wasRestarting) {
        wasRestarting = false;
        btnRestart.disabled = false;
        btnStart.disabled = false;
        btnEnd.disabled = false;
        document.getElementById("restartHint").textContent =
          restart.error || "FAST-LIO restarted. Click Start to zero X, Y, and Z.";
      }
      if (data.have_imu) {
        imu.textContent = data.source;
        imu.className = "pill ok";
        still.textContent = data.still ? "STILL" : "MOVING";
        still.className = data.still ? "pill ok" : "pill bad";
        document.getElementById("livePitch").textContent = fmtDeg(data.pitch);
        document.getElementById("liveRoll").textContent = fmtDeg(data.roll);
        if (data.accel) {
          document.getElementById("lidarAx").textContent = fmtG(data.accel[0]);
          document.getElementById("lidarAy").textContent = fmtG(data.accel[1]);
          document.getElementById("lidarAz").textContent = fmtG(data.accel[2]);
        }
      }
      if (data.fc_imu && data.fc_imu.valid) {
        fcImu.textContent = "FC IMU";
        fcImu.className = "pill ok";
        document.getElementById("fcAx").textContent = fmtG(data.fc_imu.accel[0]);
        document.getElementById("fcAy").textContent = fmtG(data.fc_imu.accel[1]);
        document.getElementById("fcAz").textContent = fmtG(data.fc_imu.accel[2]);
        document.getElementById("fcPitch").textContent = fmtDeg(data.fc_imu.pitch);
        document.getElementById("fcRoll").textContent = fmtDeg(data.fc_imu.roll);
      } else {
        fcImu.textContent = "WAITING FOR FC IMU";
        fcImu.className = "pill warn";
        document.getElementById("fcAx").textContent = "—";
        document.getElementById("fcAy").textContent = "—";
        document.getElementById("fcAz").textContent = "—";
        document.getElementById("fcPitch").textContent = "—";
        document.getElementById("fcRoll").textContent = "—";
      }
      if (data.fc_attitude && data.fc_attitude.valid) {
        document.getElementById("attPitch").textContent = fmtDeg(data.fc_attitude.pitch);
        document.getElementById("attRoll").textContent = fmtDeg(data.fc_attitude.roll);
      } else {
        document.getElementById("attPitch").textContent = "—";
        document.getElementById("attRoll").textContent = "—";
      }
      if (restart.restarting) {
        posePill.textContent = "RESTARTING";
        posePill.className = "pill warn";
      } else if (data.pose && data.pose.valid) {
        posePill.textContent = "POSE VALID";
        posePill.className = "pill ok";
        document.getElementById("liveX").textContent = fmtM(data.pose.x);
        document.getElementById("liveY").textContent = fmtM(data.pose.y);
        document.getElementById("liveZ").textContent = fmtM(data.pose.z);
      } else {
        posePill.textContent = "WAITING FOR POSE";
        posePill.className = "pill warn";
      }
      const distHint = document.getElementById("distHint");
      if (data.distance && data.distance.measuring) {
        distHint.textContent = "Measuring. Move the drone, then click End.";
      } else if (distHint.textContent.startsWith("Measuring.")) {
        distHint.textContent = "Wait until the pose is valid, then click Start.";
      }
    }

    document.getElementById("btnTilt").onclick = async () => {
      const button = document.getElementById("btnTilt");
      button.disabled = true;
      document.getElementById("tiltHint").textContent = "Measuring tilt. Hold the drone still.";
      const response = await fetch("/api/tilt", { method: "POST" });
      const data = await response.json();
      button.disabled = false;
      if (!data.ok) {
        document.getElementById("tiltHint").textContent = data.error;
        document.getElementById("tiltResult").textContent = data.error;
        return;
      }
      document.getElementById("measPitch").textContent = fmtDeg(data.pitch);
      document.getElementById("measRoll").textContent = fmtDeg(data.roll);
      document.getElementById("tiltHint").textContent = `Averaged ${data.samples} still samples.`;
      document.getElementById("tiltResult").textContent = data.command;
    };

    document.getElementById("btnRestart").onclick = async () => {
      const button = document.getElementById("btnRestart");
      button.disabled = true;
      document.getElementById("restartHint").textContent = "Restarting FAST-LIO. Hold the drone still.";
      document.getElementById("btnStart").disabled = true;
      document.getElementById("btnEnd").disabled = true;
      const response = await fetch("/api/lio/restart", { method: "POST" });
      const data = await response.json();
      if (!data.ok) {
        button.disabled = false;
        document.getElementById("restartHint").textContent = data.error;
        return;
      }
      wasRestarting = true;
    };

    document.getElementById("btnStart").onclick = async () => {
      const response = await fetch("/api/distance/start", { method: "POST" });
      const data = await response.json();
      if (!data.ok) {
        document.getElementById("distHint").textContent = data.error;
        return;
      }
      document.getElementById("liveX").textContent = fmtM(0);
      document.getElementById("liveY").textContent = fmtM(0);
      document.getElementById("liveZ").textContent = fmtM(0);
      document.getElementById("distHint").textContent = "Live position zeroed. Move the drone, then click End.";
      document.getElementById("distResult").textContent =
        `Start  X ${fmtM(data.start.x)}  Y ${fmtM(data.start.y)}  Z ${fmtM(data.start.z)}`;
    };

    document.getElementById("btnEnd").onclick = async () => {
      const response = await fetch("/api/distance/end", { method: "POST" });
      const data = await response.json();
      if (!data.ok) {
        document.getElementById("distHint").textContent = data.error;
        document.getElementById("distResult").textContent = data.error;
        return;
      }
      document.getElementById("dx").textContent = fmtM(data.dx);
      document.getElementById("dy").textContent = fmtM(data.dy);
      document.getElementById("dz").textContent = fmtM(data.dz);
      document.getElementById("distance").textContent = fmtM(data.distance);
      document.getElementById("horizontal").textContent = fmtM(data.horizontal);
      document.getElementById("distHint").textContent = "Distance measured.";
      document.getElementById("distResult").textContent =
        `Start  X ${fmtM(data.start.x)}  Y ${fmtM(data.start.y)}  Z ${fmtM(data.start.z)}\\n` +
        `End    X ${fmtM(data.end.x)}  Y ${fmtM(data.end.y)}  Z ${fmtM(data.end.z)}\\n` +
        `Distance ${fmtM(data.distance)} m`;
    };

    setInterval(refresh, 200);
    refresh();
  </script>
</body>
</html>
"""


def guess_host_ip(lidar_ip: str) -> str:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect((lidar_ip, 9))
        return sock.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


def _std(values: list[float]) -> float:
    mean = sum(values) / len(values)
    return math.sqrt(sum((v - mean) ** 2 for v in values) / len(values))


class Calibrator:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.samples: deque[tuple[float, tuple[float, float, float], tuple[float, float, float]]] = deque(maxlen=800)
        self.source = "WAITING FOR IMU"
        self.pose = {"valid": False, "x": 0.0, "y": 0.0, "z": 0.0}
        self.start_pose: dict | None = None
        self.origin: dict | None = None
        self.measuring = False
        self.restarting = False
        self.restart_error: str | None = None
        self.last_log = 0.0
        self.fc_imu: dict | None = None
        self.fc_imu_at = 0.0
        self.fc_attitude: dict | None = None
        self.fc_attitude_at = 0.0

    def add_imu(self, gyro: tuple[float, float, float], accel: tuple[float, float, float]) -> None:
        with self.lock:
            self.samples.append((time.time(), gyro, accel))

    def set_fc_imu(self, accel_g: tuple[float, float, float]) -> None:
        with self.lock:
            pitch, roll = tilt_from_fc_accel(*accel_g)
            self.fc_imu = {
                "valid": True,
                "accel": [float(accel_g[0]), float(accel_g[1]), float(accel_g[2])],
                "pitch": float(pitch),
                "roll": float(roll),
            }
            self.fc_imu_at = time.time()

    def set_fc_attitude(self, roll_rad: float, pitch_rad: float, yaw_rad: float) -> None:
        with self.lock:
            # MAVLink ATTITUDE is radians. Show degrees only; keep the FC signs.
            self.fc_attitude = {
                "valid": True,
                "roll": math.degrees(float(roll_rad)),
                "pitch": math.degrees(float(pitch_rad)),
                "yaw": math.degrees(float(yaw_rad)),
            }
            self.fc_attitude_at = time.time()

    def set_pose(self, pose: dict) -> None:
        with self.lock:
            if self.restarting:
                return
            self.pose = {
                "valid": bool(pose.get("valid")),
                "x": float(pose.get("x", 0.0)),
                "y": float(pose.get("y", 0.0)),
                "z": float(pose.get("z", 0.0)),
            }

    def _relative_pose_locked(self) -> dict:
        pose = dict(self.pose)
        if self.origin is None or not pose["valid"]:
            return pose
        return {
            "valid": True,
            "x": pose["x"] - self.origin["x"],
            "y": pose["y"] - self.origin["y"],
            "z": pose["z"] - self.origin["z"],
        }

    def live(self) -> dict:
        with self.lock:
            pose = self._relative_pose_locked()
            measuring = self.measuring
            source = self.source
            restarting = self.restarting
            restart_error = self.restart_error
            sample = self.samples[-1] if self.samples else None
            fc_imu = dict(self.fc_imu) if self.fc_imu and (time.time() - self.fc_imu_at) < 1.0 else None
            fc_attitude = (
                dict(self.fc_attitude)
                if self.fc_attitude and (time.time() - self.fc_attitude_at) < 1.0
                else None
            )
        payload = {
            "have_imu": sample is not None,
            "source": source,
            "pose": pose,
            "distance": {"measuring": measuring},
            "restart": {"restarting": restarting, "error": restart_error},
            "fc_imu": fc_imu or {"valid": False, "accel": [0.0, 0.0, 0.0], "pitch": 0.0, "roll": 0.0},
            "fc_attitude": fc_attitude or {"valid": False, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
        }
        if sample is None:
            return payload
        _t, gyro, accel = sample
        pitch, roll = tilt_from_accel(*accel)
        gyro_norm = math.sqrt(sum(v * v for v in gyro))
        accel_norm = math.sqrt(sum(v * v for v in accel))
        payload.update(
            {
                "pitch": pitch,
                "roll": roll,
                "accel": list(accel),
                "gyro_norm": gyro_norm,
                "still": gyro_norm <= MAX_GYRO_RAD_S and MIN_ACCEL_G <= accel_norm <= MAX_ACCEL_G,
            }
        )
        return payload

    def measure_tilt(self, seconds: float = MEASURE_SECONDS) -> dict:
        deadline = time.time() + seconds
        while time.time() < deadline:
            time.sleep(0.05)
        start = time.time() - seconds
        with self.lock:
            window = [sample for sample in self.samples if sample[0] >= start]
        if len(window) < 40:
            return {"ok": False, "error": "Not enough IMU samples. Check that the lidar is powered and sending data."}
        pitches = []
        rolls = []
        for _t, gyro, accel in window:
            gyro_norm = math.sqrt(sum(v * v for v in gyro))
            accel_norm = math.sqrt(sum(v * v for v in accel))
            if gyro_norm > MAX_GYRO_RAD_S or not (MIN_ACCEL_G <= accel_norm <= MAX_ACCEL_G):
                return {"ok": False, "error": "The drone moved during the tilt measurement. Hold it level and still, then measure again."}
            pitch, roll = tilt_from_accel(*accel)
            pitches.append(pitch)
            rolls.append(roll)
        pitch = sum(pitches) / len(pitches)
        roll = sum(rolls) / len(rolls)
        if _std(pitches) > MAX_ANGLE_STD_DEG or _std(rolls) > MAX_ANGLE_STD_DEG:
            return {"ok": False, "error": "The tilt reading was unsteady. Hold the drone still, then measure again."}
        command = (
            f"python drone/pose_feed.py --mount-roll {roll:.2f} --mount-pitch {pitch:.2f} "
            f"--mount-yaw {DEFAULT_MOUNT_YAW_DEG:.0f}"
        )
        return {"ok": True, "pitch": pitch, "roll": roll, "samples": len(window), "command": command}

    def begin_restart(self) -> dict:
        with self.lock:
            if self.restarting:
                return {"ok": False, "error": "FAST-LIO is already restarting."}
            self.restarting = True
            self.restart_error = None
            self.origin = None
            self.start_pose = None
            self.measuring = False
            self.pose = {"valid": False, "x": 0.0, "y": 0.0, "z": 0.0}
            return {"ok": True}

    def finish_restart(self, error: str | None) -> None:
        with self.lock:
            self.restarting = False
            self.restart_error = error

    def start_distance(self) -> dict:
        with self.lock:
            if self.restarting:
                return {"ok": False, "error": "FAST-LIO is restarting. Wait until the pose is valid."}
            if not self.pose["valid"]:
                return {"ok": False, "error": "Pose is not valid yet. Hold the drone still until tracking starts."}
            self.origin = dict(self.pose)
            self.start_pose = {"valid": True, "x": 0.0, "y": 0.0, "z": 0.0}
            self.measuring = True
            return {"ok": True, "start": dict(self.start_pose)}

    def end_distance(self) -> dict:
        with self.lock:
            if self.restarting:
                return {"ok": False, "error": "FAST-LIO is restarting. Wait until the pose is valid."}
            if self.start_pose is None or not self.measuring:
                return {"ok": False, "error": "Click Start before End."}
            if not self.pose["valid"]:
                return {"ok": False, "error": "Pose is not valid. Wait for tracking, then click End again."}
            start = dict(self.start_pose)
            end = self._relative_pose_locked()
            self.measuring = False
        dx = end["x"] - start["x"]
        dy = end["y"] - start["y"]
        dz = end["z"] - start["z"]
        return {
            "ok": True,
            "start": start,
            "end": end,
            "dx": dx,
            "dy": dy,
            "dz": dz,
            "distance": math.sqrt(dx * dx + dy * dy + dz * dz),
            "horizontal": math.hypot(dx, dy),
        }


def start_fc_imu(cal: Calibrator, relay_host: str, relay_port: int) -> None:
    def loop() -> None:
        while True:
            sock = None
            try:
                sock = socket.create_connection((relay_host, relay_port), timeout=5)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(0.5)
                buf = b""
                hello = None
                last_request = 0.0
                while True:
                    now = time.time()
                    if hello is not None and now - last_request >= 5.0:
                        target_system = hello.get("target_system") or 1
                        target_component = hello.get("target_component") or 1
                        for msg_id, interval_us in ((27, 50000), (30, 50000)):
                            request = {
                                "type": "send",
                                "msg": "COMMAND_LONG",
                                "fields": {
                                    "target_system": target_system,
                                    "target_component": target_component,
                                    "command": 511,
                                    "confirmation": 0,
                                    "param1": msg_id,
                                    "param2": interval_us,
                                    "param3": 0,
                                    "param4": 0,
                                    "param5": 0,
                                    "param6": 0,
                                    "param7": 0,
                                },
                            }
                            sock.sendall((json.dumps(request) + "\n").encode("utf-8"))
                        last_request = now
                    try:
                        chunk = sock.recv(8192)
                    except socket.timeout:
                        continue
                    if not chunk:
                        raise RuntimeError("relay closed the connection")
                    buf += chunk
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        if not raw.strip():
                            continue
                        payload = json.loads(raw.decode("utf-8"))
                        if payload.get("type") == "hello":
                            hello = payload
                            last_request = 0.0
                            continue
                        fields = payload.get("fields") or {}
                        if payload.get("msg") == "ATTITUDE":
                            cal.set_fc_attitude(
                                float(fields.get("roll", 0.0)),
                                float(fields.get("pitch", 0.0)),
                                float(fields.get("yaw", 0.0)),
                            )
                            continue
                        if payload.get("msg") != "RAW_IMU":
                            continue
                        # ArduPilot RAW_IMU acceleration is milli-g.
                        cal.set_fc_imu(
                            (
                                float(fields.get("xacc", 0.0)) / 1000.0,
                                float(fields.get("yacc", 0.0)) / 1000.0,
                                float(fields.get("zacc", 0.0)) / 1000.0,
                            )
                        )
            except Exception as exc:
                print(f"[calibrate] FC IMU unavailable: {exc}", flush=True)
                time.sleep(1.0)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    threading.Thread(target=loop, daemon=True).start()


def start_fake(cal: Calibrator, pitch_deg: float, roll_deg: float) -> None:
    pitch = math.radians(pitch_deg)
    roll = math.radians(roll_deg)
    ax = math.sin(pitch)
    ay = math.cos(pitch) * math.sin(roll)
    az = math.cos(pitch) * math.cos(roll)
    cal.source = "FAKE IMU"
    started = time.time()

    def loop() -> None:
        while True:
            cal.add_imu((0.0, 0.0, 0.0), (ax, ay, az))
            cal.set_fc_imu((0.0, 0.0, -1.0))
            elapsed = time.time() - started
            cal.set_pose({"valid": True, "x": 0.20 * elapsed, "y": 0.0, "z": 0.0})
            time.sleep(0.005)

    threading.Thread(target=loop, daemon=True).start()


def start_official_lio(cal: Calibrator, bridge_url: str) -> None:
    import urllib.request

    cal.source = "LIDAR IMU"

    def loop() -> None:
        while True:
            try:
                with urllib.request.urlopen(bridge_url, timeout=0.5) as response:
                    payload = json.loads(response.read().decode("utf-8"))
            except Exception:
                time.sleep(0.05)
                continue
            imu = payload.get("imu")
            if imu is not None:
                cal.add_imu(tuple(imu["gyro"]), tuple(imu["accel_g"]))
            pose = payload.get("pose") or {"valid": False, "x": 0.0, "y": 0.0, "z": 0.0}
            cal.set_pose(pose)
            now = time.time()
            if now - cal.last_log >= 1.0:
                cal.last_log = now
                print(
                    "[calibrate] official pose valid=%s x=%.3f y=%.3f z=%.3f"
                    % (pose.get("valid"), pose.get("x", 0.0), pose.get("y", 0.0), pose.get("z", 0.0)),
                    flush=True,
                )
            time.sleep(0.02)

    threading.Thread(target=loop, daemon=True).start()


def start_lidar(cal: Calibrator, lidar_ip: str, host_ip: str, mount_r: np.ndarray):
    from drone.fastlio import FastLIO2
    from drone.livox import Mid360SClient

    lidar = Mid360SClient(lidar_ip=lidar_ip, host_ip=host_ip)
    info = lidar.discover()
    if info is None:
        print("[calibrate] Mid-360S discovery timed out; still listening for packets", flush=True)
    else:
        print(
            f"[calibrate] lidar type={info['dev_type']} sn={info['serial']} ip={info['lidar_ip']}",
            flush=True,
        )
        if info["dev_type"] != DEV_TYPE_MID360S:
            print("[calibrate] warning: discovered device is not Mid-360S type 35", flush=True)
        if info.get("lidar_ip"):
            lidar.lidar_ip = info["lidar_ip"]
    lidar.configure()
    cal.source = "LIDAR IMU"
    lio = FastLIO2()

    def loop() -> None:
        while lidar.running:
            imu_batch, scans = lidar.drain_lio_inputs()
            for timestamp_s, gyro, accel in imu_batch:
                cal.add_imu(tuple(gyro), tuple(accel))
                gyro_body = mount_r @ np.asarray(gyro, dtype=np.float64)
                accel_body = mount_r @ np.asarray(accel, dtype=np.float64)
                lio.add_imu(timestamp_s, tuple(gyro_body), tuple(accel_body))
            if scans:
                points = np.asarray(scans[-1], dtype=np.float64)
                if points.size:
                    points = (mount_r @ points.reshape(-1, 3).T).T
                lio.add_scan(points)
            pose = lio.pose()
            cal.set_pose(pose)
            now = time.time()
            if now - cal.last_log >= 1.0:
                cal.last_log = now
                print(
                    "[calibrate] pose valid=%s x=%.3f y=%.3f z=%.3f vx=%.3f vy=%.3f vz=%.3f updates=%s match_fail=%s matched=%s"
                    % (
                        pose["valid"],
                        pose["x"],
                        pose["y"],
                        pose["z"],
                        pose["vx"],
                        pose["vy"],
                        pose["vz"],
                        pose["updates"],
                        pose["match_failures"],
                        pose["last_matched"],
                    ),
                    flush=True,
                )
            time.sleep(0.002)

    threading.Thread(target=loop, daemon=True).start()
    return lidar


def restart_official_lio(cal: Calibrator, bridge_url: str) -> None:
    import urllib.request

    error = None
    try:
        completed = subprocess.run(
            OFFICIAL_LIO_RESTART,
            check=False,
            capture_output=True,
            text=True,
            timeout=40,
        )
        if completed.returncode != 0:
            detail = (completed.stderr or completed.stdout or "docker restart failed").strip()
            raise RuntimeError(detail)
        deadline = time.time() + OFFICIAL_LIO_READY_SECONDS
        ready = False
        while time.time() < deadline:
            try:
                with urllib.request.urlopen(bridge_url, timeout=0.5) as response:
                    payload = json.loads(response.read().decode("utf-8"))
                pose = payload.get("pose") or {}
                if pose.get("valid"):
                    ready = True
                    break
            except Exception:
                pass
            time.sleep(0.2)
        if not ready:
            error = "FAST-LIO restarted, but the pose did not become valid. Hold the drone still and restart again."
    except Exception as exc:
        error = f"FAST-LIO restart failed: {exc}"
    cal.finish_restart(error)
    if error:
        print(f"[calibrate] {error}", flush=True)
    else:
        print("[calibrate] official FAST-LIO restarted", flush=True)


def make_handler(cal: Calibrator, official_lio: bool, bridge_url: str):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args) -> None:
            return

        def _send(self, code: int, body: bytes, content_type: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path == "/":
                self._send(200, PAGE.encode("utf-8"), "text/html; charset=utf-8")
                return
            if path == "/api/live":
                self._send(200, json.dumps(cal.live()).encode("utf-8"), "application/json")
                return
            self._send(404, b"not found", "text/plain")

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            if path == "/api/tilt":
                payload = cal.measure_tilt()
            elif path == "/api/distance/start":
                payload = cal.start_distance()
            elif path == "/api/distance/end":
                payload = cal.end_distance()
            elif path == "/api/lio/restart":
                if not official_lio:
                    payload = {"ok": False, "error": "Restart is available when the page is using official FAST-LIO."}
                else:
                    payload = cal.begin_restart()
                    if payload.get("ok"):
                        threading.Thread(
                            target=restart_official_lio,
                            args=(cal, bridge_url),
                            daemon=True,
                        ).start()
            else:
                self._send(404, b"not found", "text/plain")
                return
            self._send(200, json.dumps(payload).encode("utf-8"), "application/json")

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="Calibrate Mid-360S tilt and measure lidar distance")
    parser.add_argument("--lidar-ip", default="192.168.1.146")
    parser.add_argument("--host-ip", default="", help="This machine's address on the lidar network")
    parser.add_argument("--http-host", default="0.0.0.0")
    parser.add_argument("--http-port", type=int, default=8090)
    parser.add_argument("--mount-roll", type=float, default=DEFAULT_MOUNT_ROLL_DEG)
    parser.add_argument("--mount-pitch", type=float, default=DEFAULT_MOUNT_PITCH_DEG)
    parser.add_argument("--mount-yaw", type=float, default=DEFAULT_MOUNT_YAW_DEG)
    parser.add_argument("--fake", action="store_true", help="Serve simulated IMU and pose instead of a lidar")
    parser.add_argument(
        "--official-lio",
        action="store_true",
        help="Read pose from the official FAST-LIO bridge instead of the Python estimator",
    )
    parser.add_argument("--bridge-url", default="http://127.0.0.1:8091/api/lio")
    parser.add_argument("--relay-host", default="127.0.0.1")
    parser.add_argument("--relay-port", type=int, default=8765)
    parser.add_argument("--fake-pitch", type=float, default=-20.0)
    parser.add_argument("--fake-roll", type=float, default=0.0)
    args = parser.parse_args()

    cal = Calibrator()
    lidar = None
    if args.fake:
        start_fake(cal, args.fake_pitch, args.fake_roll)
        cal.set_fc_imu((0.0, 0.0, -1.0))
        print(f"[calibrate] fake IMU pitch={args.fake_pitch:.2f} roll={args.fake_roll:.2f}", flush=True)
    elif args.official_lio:
        print(f"[calibrate] official FAST-LIO bridge {args.bridge_url}", flush=True)
        print(f"[calibrate] FC IMU from relay {args.relay_host}:{args.relay_port}", flush=True)
        start_fc_imu(cal, args.relay_host, args.relay_port)
        start_official_lio(cal, args.bridge_url)
    else:
        print(f"[calibrate] FC IMU from relay {args.relay_host}:{args.relay_port}", flush=True)
        start_fc_imu(cal, args.relay_host, args.relay_port)
        host_ip = args.host_ip or guess_host_ip(args.lidar_ip)
        mount_r = mount_rotation(args.mount_roll, args.mount_pitch, args.mount_yaw)
        print(
            f"[calibrate] lidar {args.lidar_ip}, host {host_ip}, "
            f"mount roll={args.mount_roll:.1f} pitch={args.mount_pitch:.1f} yaw={args.mount_yaw:.1f}",
            flush=True,
        )
        print("[calibrate] stop pose_feed.py first; both programs need the lidar ports", flush=True)
        lidar = start_lidar(cal, args.lidar_ip, host_ip, mount_r)

    server = ThreadingHTTPServer(
        (args.http_host, args.http_port),
        make_handler(cal, args.official_lio, args.bridge_url),
    )
    print(f"[calibrate] UI: http://127.0.0.1:{args.http_port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("[calibrate] stopping", flush=True)
    finally:
        server.server_close()
        if lidar is not None:
            lidar.close()


if __name__ == "__main__":
    main()
