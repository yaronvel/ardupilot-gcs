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
