# ArduPilot GCS

Web ground station for an ArduPilot Copter. All operator logic lives in the browser. The drone companion computer only relays commands to ArduPilot.

```
Browser UI  --JSON/WebSocket-->  local GCS server  --JSON/TCP-->  drone CPU relay  --MAVLink-->  ArduPilot
     ^                                                                              |
     +------------------------------- telemetry ------------------------------------+
```

## What the UI can do

- Link, mode, arm state, GPS, battery
- Arm / disarm
- Set Copter flight modes
- Guided takeoff, land, RTL, loiter
- Yaw, speed, set home, reboot
- Click-to-fly guided reposition
- Body-frame velocity pad
- Live map, horizon, compass, telemetry
- Parameter read / write
- Mission add, upload, download, start, clear

## Run locally with the built-in simulator

```bash
cd ~/Projects/ardupilot-gcs
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python run.py
```

Open [http://127.0.0.1:8080](http://127.0.0.1:8080).

The built-in simulator speaks a Copter-like MAVLink subset so the UI can be exercised without hardware. It is not official ArduPilot SITL.

## Point the relay at real ArduPilot or SITL

On the drone CPU (or this machine, if the flight controller is reachable):

```bash
python relay/relay.py --master /dev/serial0 --baud 921600 --port 8765
```

On the laptop:

```bash
python gcs/server.py --relay-host <drone-ip> --relay-port 8765
```

Or keep the all-in-one launcher and skip the built-in sim:

```bash
python run.py --no-sim --master udp:127.0.0.1:14550
```

The relay never arms, takes off, or changes mode on its own. It encodes the MAVLink messages the UI asked for and returns telemetry.

On a Raspberry Pi 5 the GPIO UART is `/dev/ttyAMA0`, not `/dev/serial0`.

## Livox pose feed instead of GPS

The web UI still owns arm, takeoff, hover, and the other flight commands. The Raspberry Pi only reads the Livox Mid-360S, estimates XYZ with FAST-LIO2, and sends that pose to ArduPilot as ExternalNav.

On the flight controller:

```bash
python param.py set GPS1_TYPE=0 VISO_TYPE=1 EK3_SRC1_POSXY=6 EK3_SRC1_VELXY=6 EK3_SRC1_POSZ=6 EK3_SRC1_VELZ=0 EK3_SRC1_YAW=1
```

Reboot the flight controller after those parameters are set.

On the Pi, keep the relay on the flight-controller UART, then start the pose feed. This lidar reports address `192.168.1.146`. `--host-ip` must be the Pi address on that same lidar network, `192.168.1.5`, not the Wi-Fi address:

```bash
python relay/relay.py --master /dev/ttyAMA0 --baud 921600 --port 8765
python drone/pose_feed.py --lidar-ip 192.168.1.146 --host-ip 192.168.1.5
```

The Mid-360S on this drone is mounted with its cable toward the nose, so the lidar +X axis faces the tail. That finned +X side is also the low side, about 20 degrees down. The pose feed defaults match that mount: `--mount-roll 0 --mount-pitch -20 --mount-yaw 180`. Pitch is positive when lidar +X points up. Yaw is positive when lidar +X turns toward the drone's left. The feed rotates lidar points and IMU samples into the drone frame before FAST-LIO2, then gravity alignment levels any leftover tilt from startup.

To calibrate, stop the pose feed and open the calibrate page:

```bash
python drone/calibrate.py --lidar-ip 192.168.1.146 --host-ip 192.168.1.5
```

Open [http://127.0.0.1:8090](http://127.0.0.1:8090). Hold the drone level and still, then click Measure tilt. The page reports X tilt as `--mount-pitch` and Y tilt as `--mount-roll`. `--mount-yaw` stays 180 for this cable direction. For distance, click Start, move the drone, then click End. The page reports ΔX, ΔY, ΔZ, and the distance between those two points.

Wait until the pose feed prints a steady NED position and the UI pill says `LIDAR pos`. Then use the same web UI to arm, take off, and hover.

The UI sets an EKF origin automatically when GPS is unavailable. The pose feed also requests that origin, because ArduPilot will not fuse ExternalNav without one.

## Set parameters from the command line

Start SITL and the GCS first, then set or read parameters:

```bash
python param.py set SIM_WIND_SPD 3 SIM_WIND_DIR 90 SIM_WIND_TURB 0.8
python param.py set SIM_WIND_TC=5 SIM_WIND_T=1 SIM_FRM_SLEW_MAX=20
python param.py set WP_ACC 2.5 PSC_NE_JERK 5
python param.py get SIM_WIND_SPD WP_ACC
```

You can also load a parm file:

```bash
python param.py load sitl.parm
```

The file can use `NAME VALUE`, `NAME=VALUE`, or `NAME,VALUE`. Lines starting with `#` are ignored.

If the GCS relay is running, `param.py` uses it so the UI can stay connected. If the relay is down, it talks MAVLink to `tcp:127.0.0.1:5760`. Use `--direct` to skip the relay.

`SIM_` parameters exist only in official SITL. They persist in `eeprom.bin` after a restart.
