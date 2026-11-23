# CAT Rover — two ESP32 controllers

The new profile uses two **classic ESP32-WROOM-32 DevKit boards**:

- **Wheel controller:** four wheel motors, eight encoder signals and radio input.
- **Excavator controller:** boom and two bucket actuators, with separate PWM/DIR
  per bucket channel. Both bucket channels allow 100% duty.

Both boards connect to the Raspberry Pi over separate USB ports. The browser
controls WASD on the wheel board and I/K/J/L on the excavator board. USB role
checks prevent swapped ports from controlling the wrong hardware.

Start with the [complete wiring and commissioning guide](docs/DUAL_ESP32_WIRING.md).
This mapping assumes WROOM boards without PSRAM using GPIO16/17; it does not
apply to ESP32-S3/C3/S2/WROVER. GPIO labels are not header positions.

## Build and upload

Espressif Arduino core 3.3.4, **ESP32 Dev Module**, 4 MB flash, no PSRAM:

```bash
./scripts/build_firmware.sh
systemctl --user stop cat-rover.service
./scripts/upload_dual_firmware.sh WHEEL_USB_PATH EXCAVATOR_USB_PATH
```

Sketches:

- [wheel_controller.ino](esp32/wheel_controller/wheel_controller.ino) — role 1.
- [excavator_controller.ino](esp32/excavator_controller/excavator_controller.ino) — role 2.
- [DualConfig.h](esp32/dual_controller/DualConfig.h) — shared commissioning flags,
  GPIO assignments, encoder calibration, actuator polarity and effort limits.

Build artifacts are in `build/wheel` and `build/excavator`. Keep motor power
disconnected during wiring/flashing. Hardware output confirmation is enabled
as previously requested; both firmwares boot stopped and require arming.

## Pi configuration and control

```bash
cp raspberry_pi/config.dual.example.json raspberry_pi/config.dual.json
# Set controller_port to the wheel USB path and excavator_port to its USB path.
python3 raspberry_pi/keyboard_drive.py --config raspberry_pi/config.dual.json
```

Use actual distinct USB paths from `/dev/serial/by-id/` or `/dev/serial/by-path/`.
The example's placeholders will not operate hardware. Existing config.json and
installed boot service are preserved until the new ports are identified.

Open **http://127.0.0.1:8080**. Release keys and click **Arm keyboard**, then
**Arm excavator** (R). Hold WASD for wheels, I/K for boom, J/L for both bucket
actuators; release stops. Space/Escape or lost browser focus disarms controls.
Both boards require their own fresh commands; a failed USB board stops paired
keyboard control. Motor-current protection, end limits and emergency power
cutoff remain hardware responsibilities. Equal effort does not synchronize
actuator positions.

Wheel, boom and bucket defaults are 255/255 effort. `--effort`, `--boom-effort`
and `--bucket-effort` accept lower values. Existing observed forward/steering
corrections are preserved. Encoders remain disabled until measured calibration
is completed; encoder-based AUTO remains locked. The Autonomous tab retains
LiDAR-based USB PWM driving with the excavator neutral.

The supplied [systemd template](scripts/cat-rover.service) uses config.dual.json
and explicit browser arming. Installation and optional neutral auto-arming
are described in the wiring guide. Only one program may own the USB ports.

## Verification and retained features

```bash
python3 -m unittest discover -s tests -v
python3 -m compileall -q raspberry_pi tests
```

[Validation record](docs/VALIDATION.md), [radio setup](docs/FS_I6_TELEOP.md),
[LiDAR navigation](docs/LIDAR_AUTONOMY.md) and [Gazebo](gazebo/README.md).
Other hardware entry points also honor controller_layout=dual; Gazebo remains
independent of physical USB. Use --config with the dual configuration.

The previous single **ESP32-S3 N16R8** firmware is retained under
`esp32/rover_controller`, with [legacy S3 wiring](docs/ESP32_WIRING.md) and
[legacy startup instructions](docs/START_AND_TROUBLESHOOT.md). Build it only
with `./scripts/build_firmware.sh legacy-s3`. Never flash that sketch onto a
classic ESP32 or mix the two pin maps.
