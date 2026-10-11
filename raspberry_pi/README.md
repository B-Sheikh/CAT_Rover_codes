# Raspberry Pi rover navigation

Integrated Pi software for start -> excavation -> drop-off stations, using
RPLIDAR A1M8, signed four-wheel encoder telemetry and an Arduino Mega motor
controller. The original root-level prototype remains separate; run commands
from this directory so its modules are not mixed with this implementation.

## Install on Raspberry Pi OS

```bash
sudo apt update
sudo apt install -y python3-venv python3-numpy python3-serial
# Optional camera support:
sudo apt install -y python3-opencv python3-picamera2
cd raspberry_pi
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
cp config.example.json config.json
```

Set stable Mega/LiDAR USB paths, measured encoder counts, body dimensions and
actual station coordinates in config.json. Wheel diameter 0.12 m and track
width 0.40 m are provisional user measurements. Encoder counts, body envelope,
and station coordinates remain examples requiring calibration.

## Firmware compatibility

This software requires the matching CAT_Rover_Integrated Mega firmware.
The existing root car_controller.ino is NOT compatible. This branch contains
only the Pi implementation and its tests; it does not replace Arduino firmware.

USB runs at 115200 baud with CRC-16/CCITT-FALSE framing, payload*HHHH followed
by newline. Firmware telemetry is:

```
T,ms,epoch,mode,fault,FL,RL,FR,RR,ch1,ch2,ch5,ch6
```

Pi commands are:

```
C,epoch,sequence,echo_ms,left_mm_s,right_mm_s
```

Counts are directional uint32 counters; wheel order FL, RL, FR, RR. Modes are
STOP=0, MANUAL=1, AUTO=2. The matching Mega owns RC arbitration and timeouts;
Pi commands cannot override MANUAL. See protocol.py for framing and decoding.

## Commission and run

```bash
python diagnostics.py --port /dev/serial/by-id/YOUR_MEGA
python lidar_check.py --config config.json
python main.py --config config.json --monitor
# After physical calibration and firmware commissioning:
python main.py --config config.json --log mission.jsonl
```

Set hardware_confirmed=true only after commissioning. Monitor mode sends zero
AUTO speed but does not disable Mega-controlled RC MANUAL. Start at the measured
origin/heading with RC STOP selected; centre sticks, arm, then select AUTO.
Each station stops and waits for terminal CONTINUE after work is complete.
No excavation or unloading actuators are controlled by this package.

The PZEM-015 in the current wiring is a standalone display with no digital
connection: this software does not log battery voltage/current or implement
a battery cutoff from that meter.

## Tests (from repository root)

```bash
python -m unittest discover -s tests_pi -v
python raspberry_pi/simulate.py
```

The simulation is explicit and never opens hardware. Hardware connection errors
do not fall back to simulated sensors. Camera tests need OpenCV and otherwise
report skipped tests.

## Limits

Short, low-speed, supervised runs on a flat static course. Occupancy-grid A*
uses encoder odometry, not SLAM or global localization. Unknown space blocks
motion; incomplete scans and stale telemetry stop AUTO. Wheel slip, narrow
passages, scan-plane blind spots and concave obstacles remain limitations.
Real hardware, RC loss behavior, stopping distance and loaded wheel PI response
must be verified on the rover before operation.
