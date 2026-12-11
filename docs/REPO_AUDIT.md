# Repository audit and file disposition

The delivered changes extend the Pi/dual-controller system in place. Legacy
single-board Python entry points and their same-name modules were quarantined
to remove import shadowing; they were moved, not deleted.

## Moved to `legacy/`

| Original root file | New location |
| --- | --- |
| `main.py` | `legacy/main.py` |
| `navigation.py` | `legacy/navigation.py` |
| `odometry.py` | `legacy/odometry.py` |
| `config.py` | `legacy/config.py` |
| `car_controller.ino` | `legacy/car_controller.ino` |
| `RC_car.ino` | `legacy/RC_car.ino` |

| Original test | New location |
| --- | --- |
| `tests/test_e2e_simulation.py` | `legacy/tests/test_e2e_simulation.py` |
| `tests/test_navigation.py` | `legacy/tests/test_navigation.py` |
| `tests/test_odometry.py` | `legacy/tests/test_odometry.py` |
| `tests/test_rl.py` | `legacy/tests/test_rl.py` |
| `tests/test_terrain.py` | `legacy/tests/test_terrain.py` |
| `tests/test_vision.py` | `legacy/tests/test_vision.py` |

## Kept and extended

- `raspberry_pi/`: retained the existing LiDAR driver, occupancy/footprint
  planning, follower, keyboard UI, serial framing, and simulation. Added the
  arena frame, EKF/localization, tag and camera tools, pitched LiDAR classifier,
  competition map/navigation, mission sequencer/runtime, Start/Stop-only dashboard,
  diagnostics, and calibration tools. Wall-derived LiDAR localization remains
  available in the existing bench workflow only.
- `esp32/dual_controller/`: retained CRC framing, two-role routing, stop logic,
  command timeout, radio behavior, and actuator limits. Added wheel encoder
  telemetry, MPU-6050 telemetry on role 1, and HX711 telemetry on role 2.
  Encoder values are sample-only; `CALIBRATION_CONFIRMED=false` and
  `MANUAL_ONLY=true` keep speed AUTO disabled.
- `tests/`: retained the working suite and added competition-frame, EKF,
  telemetry, terrain, mission and timer regressions. Existing Gazebo and
  noncompetition profiles remain available. `test_core.py` is the active Pi
  protocol/navigation test; stale root-API tests are kept under `legacy/tests/`.
- `docs/`: kept the existing setup material and added commissioning and
  localization guidance. No ToF, limit-switch, ultrasonic, GPS, compass,
  battery, or current-sensing implementation was added.

## Replaced behavior in competition mode

Competition mode uses arena-fixed rectangular coordinates and the encoder/gyro
EKF corrected by surveyed AprilTags. It does not use wall returns for pose or
obstacle evidence. Missions use absolute rulebook coordinates, automatic dig
and dump sequencing, an arena virtual fence, and a browser that accepts Start
and Stop plus telemetry. The existing relative, operator-confirmed missions are retained for
bench use. See [LOCALIZATION.md](LOCALIZATION.md) for the actual data flow and
remaining physical commissioning work.

## Baseline and verification

The stated baseline had 181 passing tests plus six import-shadowing errors.
Quarantining the root legacy modules removed the collision. Current command:

```powershell
python -m unittest discover -s tests -v
```

Also run `python -m compileall -q raspberry_pi tests`. Toolchain-dependent
firmware and POSIX serial tests may skip where those tools are unavailable;
software tests do not establish hardware performance.
