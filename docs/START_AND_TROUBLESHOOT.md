> **Legacy single ESP32-S3 setup.** For the new two-board system, use
> [DUAL_ESP32_WIRING.md](DUAL_ESP32_WIRING.md). Do not mix the pin maps.

# ESP32-S3 upload and operation

## Automatic keyboard readiness at Pi boot

On this Pi, the user service `cat-rover.service` is installed and enabled, and
user lingering is enabled for `fire` so it starts without a desktop/SSH login.
It runs the project virtual environment with `--auto-arm`. Wheels and excavator
arm through neutral handshakes after fresh ESP32 telemetry arrives. Outputs
stay zero until a focused dashboard at http://localhost:8080 claims control
with all keys released. The first focused page claims both controls
automatically; WASD drives, I/K controls boom and J/L controls bucket.

Stop motion, focus loss and lost browser input return the controller to neutral
standby. In this explicitly requested mode the service restores armed readiness,
but the stopped browser does not automatically resume control: release keys and
click Arm or refresh/refocus the dashboard. Physical receiver stop and hardware
faults continue to override motion. Autonomous controls can yield keyboard
standby so the two command sources cannot drive simultaneously.

Stop the controller and disarm from the terminal:

```bash
systemctl --user stop cat-rover.service
```

Disable it now and on subsequent boots:

```bash
systemctl --user disable --now cat-rover.service
```

Enable it again, including future boots:

```bash
systemctl --user enable --now cat-rover.service
```

Inspect with `systemctl --user status cat-rover.service`. Do not launch a second
`keyboard_drive.py` while the service owns the USB device. The service unit is
maintained in `scripts/cat-rover.service` and installed under
`~/.config/systemd/user/`. It retries if USB is absent at boot. For a native-USB
S3 that enumerates but emits no telemetry, startup performs a bounded controller
reset before arming. Connection failure stops outputs and lets systemd retry.
Stopping the service sends zero commands and requests controller STOP.

## Firmware and wiring

Use [ESP32_WIRING.md](ESP32_WIRING.md). All assignments are GPIO numbers.
The previous classic ESP32 wiring and firmware are incompatible with this S3 map.
Front RPWM/LPWM are 12/13 and 14/15; enables are 1/2 and 39/40. Rear PWM/DIR
are 16/17 and 18/21. iBUS RX is 41. Encoders are disabled; GPIO4–11 remain reserved. Boom DIR/enable
are 42/3; bucket PWM1/PWM2 are 47/48 and shared DIR is 38; the emergency contactor
independently cuts motor power. No GPIO4 E-stop contact is expected.

Upload `esp32/rover_controller/rover_controller.ino` and the adjacent header.
In Arduino IDE select:

| Setting | Value |
| --- | --- |
| Board | ESP32S3 Dev Module |
| Espressif Arduino core | 3.3.4 |
| Flash size | 16 MB (128 Mb) |
| Flash mode | QIO, 80 MHz |
| PSRAM | OPI PSRAM |
| Partition scheme | 16 MB Flash (3 MB APP/9.9 MB FATFS) |
| USB mode | Hardware CDC and JTAG |
| USB CDC On Boot | Enabled |
| Upload mode | UART0 / Hardware CDC |

These settings follow the [Espressif Tools Menu](https://docs.espressif.com/projects/arduino-esp32/en/latest/guides/tools_menu.html)
and [USB instructions](https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html).
Use the native USB connector. A USB-UART bridge connector instead needs CDC
On Boot disabled and uses UART0; it will have a different serial device path.
Do not select OPI **flash** for the WROOM-1 N16R8: OPI is its PSRAM setting.

The included CLI helper builds without uploading:

```bash
ARDUINO_CLI=.tools/arduino-cli ./scripts/build_firmware.sh legacy-s3
```

With motor power removed, test boot/reset and verify the supplies, buffers,
pulldowns, driver selectors and motor-power cutoff. Set `HARDWARE_CONFIRMED=true`
in HardwareConfig.h only after those checks. Upload with motor power still off,
then raise the wheels for the first direction tests. `MOTOR_SIGN` changes each
wheel's direction in FL, RL, FR, RR order. Do not change encoder sign to fix
motor direction. No software sets the hardware confirmation automatically.

## WASD keyboard control over USB

On this Pi, from `/home/fire/CAT_Rover_ESP32`:

```bash
python3 raspberry_pi/keyboard_drive.py
```

If serial access is unavailable, install `python3-serial` and check membership
in `dialout`; log out/in after adding that membership. Use
`ls -l /dev/serial/by-id/` to identify the controller. The detected device in
this session was `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_A0:F2:62:E2:E9:34-if00`
(`/dev/ttyACM0`); native USB identifiers can change after changing USB mode.
Override detection explicitly if required:

```bash
python3 raspberry_pi/keyboard_drive.py --device /dev/ttyACM0 --effort 64
```

Only one controller/serial monitor can use the device at once. Open
http://127.0.0.1:8080 locally. For another computer's keyboard, start the
program on the Pi and forward its loopback port:

```bash
ssh -L 8080:127.0.0.1:8080 fire@PI_IP
```

Open http://127.0.0.1:8080 on that computer. Leave the driving tab focused.

1. Release all keys and click **Arm keyboard**. Wait for KEYBOARD/DRIVING.
2. Hold W forward, S reverse, A pivot left, D pivot right. W+A and W+D steer
   while moving. Opposite keys cancel. Releasing all keys requests zero PWM.
3. Space, Escape or **Stop / disarm** disarms. Changing window/tab also disarms.
   After any disconnect or controller reset, release keys and explicitly arm again.

The operator front is now the former rear: `MANUAL_FORWARD_SIGN=-1` reverses
USB keyboard and radio translation. `STEERING_SIGN=-1` corrects the observed
steering polarity so A turns left and D turns right, including combined keys.
Motor-driver GPIO assignments remain tied to their physical connectors.

Default effort is now 255/255 (full power), as requested. `--effort` accepts
1–255, capped again in firmware. Use `--effort 64` for lower wheel effort.
This is open-loop wheel effort. Encoders, calibrated wheel dimensions, LiDAR,
camera and a bound radio are not required. Boom and bucket require the separate
excavator arming sequence below. Browser requests replace current key state rather than building
a motion queue. Commands carry CRC, sequence, epoch and ESP32 timestamps;
mode entry requires a zero command before motion. Only one browser tab may arm.

The browser sends state at 20 Hz, the Pi sends USB commands at 20 Hz, and the
ESP32 applies control at 50 Hz. The Pi disarms after 250 ms without fresh
browser input or telemetry; the ESP32 stops after 300 ms without accepted
commands. These are separate timeout layers, not a guaranteed total stopping
time. Normal key release is sent immediately, subject to scheduling and link
delay. Loss of browser focus is best-effort immediate stop plus timeout backup.

If the receiver is connected and sending valid frames, CH5 low or CH6 disarm
stops keyboard control; CH5 middle requests radio MANUAL. Use CH5 high and CH6
armed to permit keyboard. Radio MANUAL still requires the normal STOP/neutral
arming sequence. A missing receiver does not prevent keyboard control.
The physical power E-stop remains independent; firmware cannot sense it.

## Radio and optional implements

Radio channel mapping follows the supplied wiring document: CH1 steering,
CH2 centred forward/reverse, CH5 three-position mode, CH6 arm. Put CH5 low,
centre CH1/CH2, arm CH6, then put CH5 middle for manual wheels. Receiver
loss or disarm stops radio control. The keyboard app may stay open while the
radio is in MANUAL, but stop the app before starting the navigation dashboard.
See [FS_I6_TELEOP.md](FS_I6_TELEOP.md) for failsafe checks.

On the split dual-controller profile, encoder capture runs on role 2 using the
GPIO map in [DUAL_ESP32_WIRING.md](DUAL_ESP32_WIRING.md); the Pi merges those
counts with role 1 wheel telemetry. The legacy S3 profile still has encoders
disabled by default, so its counts stay zero. Do not interpret zero counts as
proof of a stationary rover. `EXCAVATION_ENABLED=true` enables the SHIELD-MD10
boom and two SHIELD-MDD10 bucket channels. The existing inhibit, hardware end
limits, physical motor-power cutoff and load holding remain necessary: the
firmware has no implement position/limit feedback.

### Keyboard excavator controls

1. Start `python3 raspberry_pi/keyboard_drive.py`, open the page and click
   **Arm keyboard**. Wait for KEYBOARD mode, then release all keys.
2. Click **Arm excavator** or press **R**. Wait for **Excavator ARMED**; the Pi
   waits for the ESP32's neutral arm acknowledgement before sending motion.
3. Hold **I/K** for opposite boom directions and **J/L** for opposite bucket
   directions. Verify actual raise/lower and curl/dump directions with short
   taps. `BOOM_SIGN` and `BUCKET_SIGN` in HardwareConfig.h reverse each implement.
4. Release the relevant keys to stop that implement. R independently disarms
   the excavator; Space/Escape, Stop ALL, focus/tab loss, stale input, or a lost
   USB link stop/disarm all motors. After a connection/reset fault, explicitly
   re-arm the keyboard and excavator.

Opposite keys cancel. WASD, boom and bucket can operate together once armed.
Keyboard implements run continuously while their keys are held and commands
remain fresh. Radio implements retain a two-second continuous-command limit;
return the stick to neutral to reset it. A direct reversal inserts a 120 ms
zero-drive pause; implement effort ramps by 16 per 20 ms (320 ms to full PWM).

Default keyboard boom and bucket PWM are now **255/255 (full power)**, as
requested. The supported overrides are:

```bash
python3 raspberry_pi/keyboard_drive.py --boom-effort 255 --bucket-effort 255
```

Both actuator PWM options accept 1..255. The existing wheel default
remains 255/255. These are effort commands, not measured actuator speed.

For the boom shield, select **PWM D9** and **DIR D12** with its two jumpers.
ESP32 GPIO3 -> U4 A8/B8 -> shield D9; ESP32 GPIO42 -> U4 A5/B5 -> shield D12.
The firmware now puts speed PWM on GPIO3 and digital direction on GPIO42.
GPIO3 PWM is zero at stop/reset; never strap it HIGH. D9/D12 are shield labels,
not ESP32 GPIO9/12. This setting applies only to the boom shield.
The bucket now uses two SHIELD-MDD10 channels, one actuator per output pair.
GPIO47 -> U4 A6/B6 -> PWM1/D3; GPIO48 -> PWM2/D10 directly with a 10 kOhm
pulldown; GPIO38 -> U4 A7/B7 -> both DIR1/D4 and DIR2/D12. Set the shield's
four selector jumpers accordingly. GPIO4 stays reserved for its encoder; do not use it for bucket PWM.
See [full wiring and power details](ESP32_WIRING.md#boom-shield-md10-and-dual-actuator-bucket-shield-mdd10).

Both channels get full requested duty (`BUCKET2_PWM_PERCENT=100`
in HardwareConfig.h). J/L commands both
together; both stop on release and share the reversal pause. Swap one motor's
leads with power disconnected if the two move in opposite mechanical directions.
Equal travel is not guaranteed without position feedback: tune the percentage
using measured unloaded travel and stop immediately if the bucket racks.

The S3's eight LEDC channels cover wheels, boom and bucket channel 1;
bucket channel 2 uses a separate MCPWM peripheral. Dashboard bucket PWM
readback describes channel 1 only; channel 2 is scaled from that applied duty.
Radio CH3/CH4 also control boom/bucket in physical radio MANUAL (CH5 middle,
CH6 armed), with all four sticks neutral for entry. Implements remain inhibited
in AUTO; autonomous station confirmation never commands excavation motors.

## Retained navigation

For physical AUTO, measure x2 counts per output-wheel turn, wheel diameters and
track/body geometry with role 2 reporting the encoder counts. Only after
calibration set `MANUAL_ONLY=false` and `CALIBRATION_CONFIRMED=true`.
Keep HARDWARE_CONFIRMED true only for verified wiring. Update matching measured
values and USB/LiDAR paths in a copy of `raspberry_pi/config.example.json`.
Then confirm Pi `hardware_confirmed` for AUTO. Keyboard control needs no config.

Install the full requirements in a Pi virtual environment for navigation:

```bash
cd /home/fire/CAT_Rover_ESP32/raspberry_pi
python3 -m venv --system-site-packages .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
cp config.example.json config.json
# Edit measured values and both USB device paths first.
python checkpoint_drive.py --config config.json
```

The navigation dashboard also binds 127.0.0.1:8080. CH5 high permits dashboard
mode selection; physical MANUAL overrides dashboard holds. AUTO depends on
fresh LiDAR, calibrated encoders and valid scan matching. A closed navigation
browser does not stop a mission; the WASD browser uses a separate deadman
heartbeat. After manual movement, restart at the exact known origin/heading
and use the guarded origin reset before AUTO. See [Gazebo](../gazebo/README.md)
for the separate navigation simulation.

## Diagnosis

- No telemetry: check USB data cable, native USB connector/CDC build setting,
  device path, dialout access, another serial owner, and uploaded firmware.
  A UART-only firmware from the adjacent folder cannot serve this USB protocol.
- Fault 2: radio missing/stale or CH6 disarm. USB arming can work without a radio;
  if a live radio blocks it, use the switches described above.
- Fault 4: HARDWARE_CONFIRMED false, PWM/watchdog setup failure, or an AUTO
  request with manual profile/calibration still disabled. Inspect the header.
- Fault 8: USB command timeout. Inspect the process/link and re-arm explicitly.
- Fault 16: encoder direction/speed/stall fault in AUTO. Inspect power,
  signals/calibration and drivetrain; select radio STOP before retrying.
- Nonzero wheel PWM but no motion: check motor supplies, logic supplies, buffer
  DIR and /OE, front enables and rear selectors. Do not raise effort against
  a stalled motor to hide an electrical/mechanical fault.

Stop controller programs before running the read-only telemetry viewer:

```bash
python3 raspberry_pi/diagnostics.py --port /dev/ttyACM0
```

The old [flash diagnosis](FLASH_DIAGNOSIS.md) describes a retired classic ESP32
on Windows; those flash failures are not measurements of this S3.

## Bucket receives no commands or will not move

Refresh the keyboard page after a controller update. Arm keyboard, then arm
excavator, and hold **J** or **L**. The page now separates `bucket_command`
(Pi request) from `bucket_output_pwm` (signed ESP32 PWM-peripheral readback).
The firmware reports its PWM setting, not electrical voltage at the driver.

- Requested command stays zero: verify J/L input, window focus and excavator
  ARMED status. I/K controls only the boom.
- Command is nonzero but firmware PWM is zero: inspect the run-limit indicator,
  reversal pause, arming or firmware fault. Release to neutral before retrying.
- Firmware PWM ramps toward +255 for J or -255 for L but an actuator stays still:
  check PWM1/D3 from GPIO47, PWM2/D10 from GPIO48, both direction inputs from
  GPIO38, selector jumpers, common ground, power and separate M1/M2 outputs.
  Check the shield ERR/OC indicators. Both channels now permit full duty.

Disconnect motor power before changing wires or jumpers. PWM readback alone
does not prove the shield receives the signal or the actuator moves.

### Bucket travel balance

Both channels reach 255/255 with the default 100% setting. `BUCKET2_PWM_PERCENT` controls channel 2's duty in both directions;
rebuild and flash after adjusting it. PWM percentage is not measured RPM.
Tune with unloaded short movements, measuring travel on both sides. Changing
load, friction and actuator speed can still create skew; the firmware has no
position feedback to detect or correct it. Do not use a fixed ratio as a
substitute for position synchronization when the mechanism requires it.
