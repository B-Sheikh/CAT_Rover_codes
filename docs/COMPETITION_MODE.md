# Competition mode and commissioning

## Frames and map

Configuration zone coordinates use the rulebook frame: X points toward the
excavation end and Y increases down the diagram. `raspberry_pi/arena_frame.py`
converts points to the repository's right-handed frame with
`y_internal = arena_height_m - Y_rulebook`; robot yaw remains
counter-clockwise positive. Keep all setup coordinates in rulebook form and
convert them at the boundary of localization, mapping, and navigation.

The two Pi example profiles use a **sample** 9.5 m by 5.5 m arena grid at
5 cm resolution (190 by 110 cells), anchored at (-0.25, -0.25) m. The assumed
play area is 9 m by 5 m. A conservative virtual fence clips traversable cells
to that area after accounting for chassis margin, stopping distance, and the
sample 10 cm pose uncertainty. The rulebook describes the arena as approximate;
confirm its usable bounds at setup before replacing these values.

Sample starting/construction zones and the excavation X threshold are stored
in rulebook coordinates. They are planning inputs, not sensed or discovered
zones. The sample tag positions and berm center are also only examples from the
worked scenario.

## Sample values and autonomy gate

`assumed_samples` in the competition profile is a commissioning worksheet for
the camera, robot, wheels, actuators, tags, berm, and optional second LiDAR.
Fields marked `MEASURE`, empty, or zero are placeholders, not measurements.
`measurement_status` remains
`MEASURE`, `hardware_confirmed` remains false, and competition autonomy must
stay inhibited until real measurements and hardware checks are recorded and
confirmed. Before opening hardware, the gate validates the camera calibration
file against the measured image resolution, the survey coordinates and tag
reacquisition waypoint against the arena bounds, the LiDAR geometry and slip
threshold, and requires HX711 load and empty-bucket checks. Competition mode
also enforces a 0.10 m minimum keep-out margin.

`competition_mode` is opt-in in the examples so existing bench workflows stay
available. The competition browser exposes Start and Stop only; it rejects all
drive, route, and actuator commands. Before clicking Start, the team must make
the required verbal hands-free declaration to the judge. Start begins onboard
marker acquisition; the localized pose must fall inside the configured start
zone before travel is permitted. No start pose or orientation is transmitted
from the browser. The runtime uses an encoder/gyro EKF with tag corrections
rather than the wall-derived LiDAR pose. The run remains inhibited until
hardware and every required measurement are confirmed. A successful software
simulation does not qualify the rover for competition.

The dashboard's **Live sensors and camera** tab shows the newest camera frame,
encoder counts, IMU yaw rate and freshness, HX711 raw/sample/noise values,
receiver channels, actuator PWM readbacks, LiDAR points and age, detected tags,
pose uncertainty, mission goal, and recent sensor history. The separate
`competition_run.jsonl` log remains the persistent run record.

The end-to-end design, equations, sample worked example, mission sequence, and
known hardware-only validation gaps are in [LOCALIZATION.md](LOCALIZATION.md).
Calibration tools are `raspberry_pi/drive_calibration.py`,
`raspberry_pi/camera_mode_probe.py`, `raspberry_pi/calibrate_camera.py`,
`raspberry_pi/latency_test.py`, and `raspberry_pi/tag_range_test.py`. Their
outputs must be measured with the actual rover and camera before changing the
gate fields.

## Test command

```powershell
python -m unittest discover -s tests -v
```

The legacy root-module tests are quarantined under `legacy/tests/` with their
matching root modules to stop Python's same-name import shadowing.
