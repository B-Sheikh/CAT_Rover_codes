# Gazebo Harmonic simulation

This is the Gazebo simulation path for the ESP32 release. The old lightweight
Python scenes are retained only for unit tests; their results are not Gazebo
results. Gazebo/WSL are not installed on the development Windows host, so
**this world, C++ watchdog and transport integration have not been executed
in Gazebo here**. XML structure/Python adapters are tested separately.

Use an Ubuntu 24.04 or 22.04 desktop with graphics support; Harmonic is available
for both according to [Gazebo's installation guide](https://gazebosim.org/docs/harmonic/install_ubuntu/).
Run simulation on the development PC, not alongside motor control on the Pi.
WSL2 with Ubuntu and working WSLg/GPU is another option, but is not installed
or configured by this package. Physical ESP32 hardware is not required.

## Install

On Ubuntu, follow the official Gazebo repository setup, then install:

```bash
sudo apt update
sudo apt install curl lsb-release gnupg
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install -y gz-harmonic libgz-sim8-dev libgz-transport13-dev libgz-plugin2-dev cmake build-essential python3-gz-transport13 python3-gz-msgs10 python3-numpy
```

Use system `python3` for this simulation so the Gazebo Python bindings are
visible. A venv must use `--system-site-packages`. The simulation does not need
pyserial/rplidar or physical USB devices. Do not install Python packages named
gazebo as a replacement for Gazebo Transport.

## Run in three terminals

Terminal 1, from `CAT_Rover_ESP32`:

```bash
bash gazebo/run_world.sh
```

This regenerates the self-contained course, builds its watchdog plugin,
validates SDF through `gz sdf -k`, and starts the world running. There must be
no missing-library/plugin/SDF error. If the watchdog cannot load, stop and fix
the build; do not bypass it. Keep real-time factor near 1: very slow rendering
or pausing the world will deliberately cause freshness faults.

Terminal 2, from the same package root:

```bash
export GZ_PARTITION=cat_rover_checkpoint
python3 gazebo/sim_radio.py
```

This publishes a clearly simulated radio: neutral STOP/ARM startup, then
centred sticks with CH5 dashboard permission. It must keep running. Ctrl+C
sends disarm. To test simulated manual forward driving instead, restart it
with `--throttle 1650 --mode manual`. Every restart first establishes a neutral
STOP state. Do not run multiple radio publishers simultaneously.

Terminal 3, from the package root:

```bash
export GZ_PARTITION=cat_rover_checkpoint
python3 raspberry_pi/checkpoint_drive.py --gazebo --config gazebo/config.gazebo.json --maps gazebo/maps --port 8080
```

Open http://127.0.0.1:8080. The backend must say **GAZEBO (simulated radio, no
physical hardware)**. Select AUTO, inspect saved paths/checkpoints, and confirm
stations. The simulated start is (0,0,0), excavation (2,0), then drops (2,2)
and (0,2). For remote access, use the same SSH localhost port-forward method
as the Pi dashboard. Never use config.gazebo.json with the physical backend.

## What is simulated

- Four articulated wheels, 0.06 m radius and 0.40 m track, a rigid chassis,
  gravity/contact friction, enclosing walls and one blocking box.
- GPU LiDAR, 360 samples at 10 Hz, 6 m range and 5 mm Gaussian noise.
- A camera topic `/cat/camera` is generated for inspection; camera-based goal
  confirmation is disabled in the navigation simulation configuration.
- Actual simulated wheel joint angles on `/cat/joints` become four encoder
  counts. The same Odometry, Grid, ICP, A* and CheckpointMission code runs.
- `/cat/scan` supplies the ranges. The bridge never subscribes to ground-truth
  pose and never fabricates valid ranges when the scan is missing.
- Commands go to `/cat/cmd_requested`. A world plugin forwards fresh commands
  to DiffDrive `/cat/cmd_vel` and replaces stale commands with zero after
  300 ms wall time. This prevents continued simulated travel if Python dies.

This is a navigation simulation, not an ESP32 emulator or an accurate model
of the specific motors, Cytron/BTS electronics, OE-37 signal noise, receiver
failsafe or wheel-speed PI. Simulated RC arbitration is an adapter, not a
firmware test. Tune mass/friction/torque from physical measurements before
using simulated performance to predict hardware performance.

## Acceptance test after the world is running

Start with a freshly restarted world and controller at the origin, with the
default centred `sim_radio.py` running. In a fourth terminal:

```bash
python3 gazebo/acceptance_test.py --timeout 900
```

The script refuses a non-Gazebo dashboard, checks fresh scan/encoder input,
requests AUTO, confirms stations and writes `gazebo_acceptance.json`. A pass
requires COMPLETE and at least two saved checkpoints. It does not certify
collision-free performance, physical firmware or the camera. Read any fault
instead of loosening checks to force a pass. A paused/lagging simulator,
unobservable scan match or skid-steer model that needs tuning can stop the run.

Inspect transport when debugging:

```bash
export GZ_PARTITION=cat_rover_checkpoint
gz topic -l
gz topic -e -t /cat/scan
```

In another run, stop the controller process during motion and verify the
watchdog stops simulated wheels. Stop the radio publisher and verify STOP.
Save the acceptance report and console/plugin errors for review. If physical
hardware is attached to the machine, `--gazebo` still opens no serial ports.

References: [Gazebo Python Transport](https://gazebosim.org/api/transport/13/python.html),
[DiffDrive](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html),
[JointStatePublisher](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1JointStatePublisher.html).
