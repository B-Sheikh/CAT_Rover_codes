# AprilTag camera and rover simulation

The simulation adapted from the supplied AprilTag localization project lives
in `raspberry_pi/apriltag_localize_sim.py` and
`raspberry_pi/apriltag_simulation.py`. It joins a synthetic camera renderer,
AprilTag detection and pose tracking, route planning, mission state machine,
and animated rover map.

## Run

```bash
python3 -m pip install -r requirements.txt
python3 raspberry_pi/apriltag_localize_sim.py demo
```

Two windows open: the rendered camera image with detected tag outlines/status,
and the arena view with the rover, route, mission stage, tags, and obstacles.
The synthetic image is processed by the same detector/tracker used by the
localization prototype. No physical camera, serial device, motor, or ESP32 is
opened. Close the camera window with `q` or Escape. Increase animation speed
with `--speed 2`; set `--seed 27` to reproduce a randomized rock/crater layout.
The window's Start, Pause, Stop, obstacle, and speed controls are available.

The default 9 m by 5 m map uses the 2 m starting zone, 2 m construction zone,
5.5 m obstacle zone, and 1.5 m excavation zone shown in the supplied arena
plan. Rock and crater positions are generated for each run because the plan
does not prescribe exact obstacle positions. Their dimensions, tag coordinates,
camera orientation, mission targets, and the CAT Rover footprint are sample
simulation inputs; edit `raspberry_pi/apriltag_sim_config.json` to match a
surveyed arena.

For a physical webcam bench session, `apriltag_localize_sim.py live` shows the
camera image beside the simulated rover. For autonomous hardware operation,
`competition_drive.py` connects the production AprilTag localizer to the EKF,
LiDAR navigator, mission runtime, and paired ESP32 controllers. That launcher
remains measurement-gated and must use measured camera calibration, surveyed
tag poses, and verified rover/sensor calibrations; the simulation values do
not satisfy those gates.
