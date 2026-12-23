#!/usr/bin/env python3
"""Raspberry Pi flight skeleton.

The companion computer owns navigation: GUIDED, arm, takeoff, a hardcoded
office traverse, Mid-360S ingest, and FAST-LIO2 mapping.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from drone.fastlio import FastLIO2Runner
from drone.livox import Mid360SClient
from drone.mapping import export_map
from livox.protocol import DEV_TYPE_MID360S

COPTER_GUIDED = 4
# Hardcoded ENU waypoints that stay inside the office and above the furniture.
# east, north, up. Cruise altitude clears desks, chairs, racks, and the whiteboard.
OFFICE_TRAVERSE = (
    (0.0, 0.0, 2.15),
    (0.0, 3.0, 2.15),
    (-5.0, 3.0, 2.15),
    (-5.0, 1.5, 2.15),
    (5.0, 1.5, 2.15),
    (5.0, 0.0, 2.15),
    (-5.0, 0.0, 2.15),
    (-5.0, -1.5, 2.15),
    (5.0, -1.5, 2.15),
    (5.0, -3.0, 2.15),
    (-5.0, -3.0, 2.15),
    (0.0, -3.0, 2.15),
    (0.0, 0.0, 2.15),
)


def wait_heartbeat(master, timeout: float = 15.0) -> None:
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if msg is not None and msg.get_srcSystem() == 1:
            print(f"[pi] heartbeat from system {msg.get_srcSystem()}", flush=True)
            return
    raise TimeoutError("no MAVLink heartbeat")


def set_mode(master, mode: int) -> None:
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavlink.MAV_CMD_DO_SET_MODE,
        0,
        mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode,
        0,
        0,
        0,
        0,
        0,
    )
    master.mav.set_mode_send(
        master.target_system,
        mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode,
    )


def arm(master) -> None:
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1,
        0,
        0,
        0,
        0,
        0,
        0,
    )


def takeoff(master, alt_m: float) -> None:
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        alt_m,
    )


def send_fastlio_pose(master, pose: dict) -> None:
    # FAST-LIO2 starts in the initial lidar frame: x forward/north, y left/west, z up.
    north = pose["x"]
    east = -pose["y"]
    down = -pose["z"]
    master.mav.vision_position_estimate_send(
        int(time.time() * 1e6),
        north,
        east,
        down,
        0.0,
        0.0,
        pose["yaw"],
    )


def goto_enu(master, east: float, north: float, up: float) -> None:
    master.mav.set_position_target_local_ned_send(
        0,
        master.target_system,
        master.target_component,
        mavlink.MAV_FRAME_LOCAL_NED,
        0b0000111111111000,
        north,
        east,
        -up,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    )


def stream_pose(master, lio: FastLIO2Runner) -> dict:
    pose = lio.pose()
    if pose["valid"]:
        send_fastlio_pose(master, pose)
    return pose


def pose_enu(pose: dict) -> tuple[float, float, float]:
    return -pose["y"], pose["x"], pose["z"]


def wait_armed(master, lio: FastLIO2Runner, timeout: float = 10.0) -> None:
    deadline = time.time() + timeout
    while time.time() < deadline:
        stream_pose(master, lio)
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=0.2)
        if msg is None:
            continue
        if msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            print("[pi] armed", flush=True)
            return
    raise TimeoutError("arming timed out")


def wait_altitude(master, lio: FastLIO2Runner, alt_m: float, timeout: float = 25.0) -> None:
    deadline = time.time() + timeout
    while time.time() < deadline:
        pose = stream_pose(master, lio)
        msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=0.2)
        rel_alt = pose["z"] if pose["valid"] else None
        if msg is not None:
            rel_alt = msg.relative_alt / 1000.0
        if rel_alt is not None and rel_alt >= alt_m * 0.9:
            print(f"[pi] reached {rel_alt:.2f} m", flush=True)
            return
    raise TimeoutError("takeoff timed out")


def fly_traverse(master, lio: FastLIO2Runner, lidar: Mid360SClient) -> None:
    print("[pi] starting hardcoded office traverse", flush=True)
    last_print = 0.0
    for index, (east, north, up) in enumerate(OFFICE_TRAVERSE, start=1):
        print(f"[pi] waypoint {index}/{len(OFFICE_TRAVERSE)} east={east:.1f} north={north:.1f} up={up:.1f}", flush=True)
        deadline = time.time() + 120.0
        while time.time() < deadline:
            pose = stream_pose(master, lio)
            goto_enu(master, east, north, up)
            if pose["valid"]:
                cur_e, cur_n, cur_u = pose_enu(pose)
                dist = math.dist((cur_e, cur_n, cur_u), (east, north, up))
                now = time.time()
                if now - last_print >= 1.0:
                    snap = lidar.snapshot()
                    print(
                        f"[pi] lio east={cur_e:.2f} north={cur_n:.2f} up={cur_u:.2f} "
                        f"map={pose['map_points']} nearest={snap['nearest_m']}",
                        flush=True,
                    )
                    last_print = now
                if dist < 0.28:
                    break
            time.sleep(0.05)
        else:
            raise TimeoutError(f"waypoint {index} timed out")
    print("[pi] office traverse complete", flush=True)


def dump_mapping(lio: FastLIO2Runner, out_dir: Path) -> None:
    points = lio.mapped_points_lio()
    outputs = export_map(points, out_dir)
    print(f"[pi] dumped FAST-LIO2 map with {len(points)} voxels", flush=True)
    for kind, path in outputs.items():
        print(f"[pi] {kind}: {path}", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description="Pi office flight skeleton")
    parser.add_argument("--master", default="tcp:127.0.0.1:5760")
    parser.add_argument("--lidar-ip", default="127.0.0.1")
    parser.add_argument("--host-ip", default="127.0.0.1")
    parser.add_argument("--takeoff-alt", type=float, default=2.15)
    parser.add_argument("--map-dir", default=str(ROOT / "maps"))
    parser.add_argument("--hover-seconds", type=float, default=0.0, help="0 means hover until Ctrl+C")
    args = parser.parse_args()

    lidar = Mid360SClient(lidar_ip=args.lidar_ip, host_ip=args.host_ip)
    info = lidar.discover()
    if info is None:
        print("[pi] Mid-360S discovery timed out; still listening for point packets", flush=True)
    else:
        print(
            f"[pi] lidar type={info['dev_type']} sn={info['serial']} ip={info['lidar_ip']}",
            flush=True,
        )
        if info["dev_type"] != DEV_TYPE_MID360S:
            print("[pi] warning: discovered device is not Mid-360S type 35", flush=True)
    lidar.configure()
    lio = FastLIO2Runner(lidar)
    print("[pi] FAST-LIO2 waiting for IMU init and first scans", flush=True)
    deadline = time.time() + 8.0
    while time.time() < deadline and not lio.pose()["valid"]:
        time.sleep(0.1)
    pose = lio.pose()
    if not pose["valid"]:
        lio.close()
        lidar.close()
        raise TimeoutError("FAST-LIO2 did not initialize")
    print(
        f"[pi] FAST-LIO2 ready x={pose['x']:.2f} y={pose['y']:.2f} z={pose['z']:.2f}",
        flush=True,
    )

    master = mavutil.mavlink_connection(args.master)
    wait_heartbeat(master)
    master.target_system = 1
    master.target_component = 1
    stream_pose(master, lio)

    print("[pi] GUIDED", flush=True)
    set_mode(master, COPTER_GUIDED)
    time.sleep(0.4)
    stream_pose(master, lio)
    print("[pi] arm", flush=True)
    arm(master)
    wait_armed(master, lio)
    print(f"[pi] takeoff {args.takeoff_alt:.1f} m", flush=True)
    takeoff(master, args.takeoff_alt)
    wait_altitude(master, lio, args.takeoff_alt)

    start = time.time()
    last_print = 0.0
    try:
        try:
            fly_traverse(master, lio, lidar)
        finally:
            dump_mapping(lio, Path(args.map_dir))
        print("[pi] hover at home", flush=True)
        while True:
            pose = stream_pose(master, lio)
            goto_enu(master, 0.0, 0.0, args.takeoff_alt)
            now = time.time()
            if now - last_print >= 1.0:
                east, north, up = pose_enu(pose) if pose["valid"] else (0.0, 0.0, 0.0)
                print(
                    f"[pi] hold east={east:.2f} north={north:.2f} up={up:.2f} map={pose.get('map_points', 0)}",
                    flush=True,
                )
                last_print = now
            if args.hover_seconds > 0 and now - start >= args.hover_seconds:
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("[pi] stopping flight", flush=True)
        dump_mapping(lio, Path(args.map_dir))
    finally:
        lio.close()
        lidar.close()


if __name__ == "__main__":
    main()
