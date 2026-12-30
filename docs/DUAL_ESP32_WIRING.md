# Two classic ESP32-WROOM-32 controllers

This is the new wiring profile. It requires **two ESP32-WROOM-32 DevKit boards
without PSRAM occupying GPIO16/17**, with their GPIO pins exposed. It does not
apply to ESP32-C3, S2, S3 or WROVER boards. All numbers below are GPIO numbers,
not header positions. D-labels are on each individual Cytron shield.

Board 1 owns four wheel motors. Board 2 owns all four wheel encoders, the boom
and both bucket actuators. Both connect separately to Raspberry Pi USB.
No data wire between the boards is required. Disconnect motor power before
rewiring. Remove the old S3 signal wires; do not attach two controller outputs
to one driver input.

## Wheel board — role 1

All four wheels use Cytron PWM/DIR drivers. The two front wheels share one
two-channel **MDD10A Rev2**, which has named pins and no selector jumpers; each rear wheel keeps
its SHIELD-MD10. Signals pass through U3, an SN74AHCT245 on regulated 5 V:
ESP32 GPIO -> buffer A -> corresponding buffer B -> driver input.

| Motor | Signal | GPIO | Buffer | Driver input / selector |
| --- | --- | --- | --- | --- |
| Front-left, MDD10A channel 1 | PWM | 13 | U3 A1/B1 | PWM1 (input pin 4) |
| Front-left, MDD10A channel 1 | DIR | 14 | U3 A2/B2 | DIR1 (input pin 5) |
| Front-right, MDD10A channel 2 | PWM | 26 | U3 A3/B3 | PWM2 (input pin 2) |
| Front-right, MDD10A channel 2 | DIR | 27 | U3 A4/B4 | DIR2 (input pin 3) |
| Front MDD10A | GND | GND | - | GND (input pin 1) |
| Rear-left SHIELD-MD10 | PWM | 18 | U3 A5/B5 | D3; select PWM D3 |
| Rear-left SHIELD-MD10 | DIR | 19 | U3 A6/B6 | D4; select DIR D4 |
| Rear-right SHIELD-MD10 | PWM | 21 | U3 A7/B7 | D9; select PWM D9 |
| Rear-right SHIELD-MD10 | DIR | 22 | U3 A8/B8 | D12; select DIR D12 |

GPIO25 and GPIO32 (the old BTS7960 enables) are now unused on this board. Remove
their wires.

### Front MDD10A Rev2 power and motors

| MDD10A terminal | Connect to |
| --- | --- |
| M1A / M1B | Front-left motor |
| M2A / M2B | Front-right motor |
| POWER + | Fused motor supply, 5-30 V |
| POWER - | Motor supply negative |

- **There is no reverse-polarity protection.** Check + and - with a meter before powering up.
- It is rated 10 A continuous per motor (30 A for at most 10 s).
- Its logic runs from the motor supply. It needs no 5 V wire from the ESP32 or Pi.
- Logic HIGH is 3-5.5 V and LOW is 0-0.5 V.

Test it without the ESP32: turn motor power off, unplug the 5-pin input connector, lift
the wheels, restore power and press the four buttons. M1A and M1B turn the front-left motor
each way; M2A and M2B the front-right. If a button does not turn its motor, the fault is the
driver, its power or the motor. The green LED shows power.

While driving, the red LEDs show what the driver received:

| Key | Front-left LED | Front-right LED |
| --- | --- | --- |
| W | M1A | M2A |
| S | M1B | M2B |

M1A or M2A lit while S is held means DIR is not arriving. No red LED means PWM is not arriving.

Source: [Cytron MDD10A manual](https://docs.google.com/document/d/1ol8nICCTTw5dAHHE_hju08cCVH2GN5_Y3cGC6B4Gbas/edit).

On the rear shields, D4 and D12 on different shields must not be joined.

Front/rear names retain the existing firmware/harness labels. If one front wheel
turns opposite to the rear wheel on the same side, turn motor power off and swap that
motor's two wires at the MDD10A (or set its `MOTOR_SIGN` to -1 and reflash).

### Which way each key drives

With keyboard forward/steering corrections included. PWM is active on all four wheels.
With `forward_only: true`, Q and E instead stop one side and keep every DIR LOW.

| Key | Front-left DIR (14) | Rear-left DIR (19) | Front-right DIR (27) | Rear-right DIR (22) |
| --- | --- | --- | --- | --- |
| S | HIGH | HIGH | HIGH | HIGH |
| W, A, D | LOW | LOW | LOW | LOW |
| Q | HIGH | HIGH | LOW | LOW |
| E | LOW | LOW | HIGH | HIGH |

The service log (`systemctl --user status cat-rover -n 50`) records the ESP32 output
for each key press.

## Wheel encoders — role 2 only

U1 is SN74LVC245A at 3.3 V. Encoder signals enter A; B goes to the ESP32.

| Wheel | A signal path | B signal path |
| --- | --- | --- |
| Front-left | U1 A1/B1 -> role 2 GPIO34 | U1 A5/B5 -> role 2 GPIO4 |
| Rear-left | U1 A2/B2 -> role 2 GPIO35 | U1 A6/B6 -> role 2 GPIO16 |
| Front-right | U1 A3/B3 -> role 2 GPIO36 / VP | U1 A7/B7 -> role 2 GPIO17 |
| Rear-right | U1 A4/B4 -> role 2 GPIO39 / VN | U1 A8/B8 -> role 2 GPIO33 |

Connect U1's B outputs to the role 2 ESP32. Encoder VCC goes to its rated
supply, GND to common ground. Never connect
5 V encoder signals directly to the ESP32. Confirm output type and voltage;
12/24 V encoder outputs require another interface. For confirmed open-collector
outputs, use 4.7–10 kOhm pullups to 3.3 V on the encoder side of U1, accounting
for existing pullups. Keep U1 DIR high and /OE low so A-side signals reach B.
GPIO34–39 are input-only and lack internal pull resistors, so their A-side
signals must not be left floating. The firmware also rejects encoder edges
closer than 1 ms; this filters fast chatter but cannot replace correct signal
biasing and common ground.

Encoder capture is enabled on role 2 (`ENCODER_CAPTURE_ENABLED`). The role 1
wheel controller still owns motor outputs. Dual Pi telemetry takes encoder
counts from role 2. AUTO remains locked until wheel diameter, x2 counts per
output-wheel revolution, encoder polarity and calibration are measured and
confirmed; current placeholder values do not enable AUTO. Once commissioned,
role 1 uses bounded feed-forward wheel effort because it has no local encoder;
the Pi uses role-2 encoder/gyro data and AprilTag corrections to estimate path.

## Excavator board — role 2

The boom keeps its SHIELD-MD10 with direct 3.3 V signals. **One BTS7960 drives both
bucket actuators**, connected in parallel. Its inputs need 5 V logic, so its signals
go through U4, the SN74AHCT245 on regulated 5 V that the front enables used before.

| Function | Board 2 GPIO | Buffer | Driver input |
| --- | --- | --- | --- |
| Boom PWM | 18 | direct | Boom SHIELD-MD10 PWM D9 |
| Boom DIR | 19 | direct | Boom SHIELD-MD10 DIR D12 |
| Bucket RPWM | 25 | U4 A1/B1 | BTS7960 RPWM |
| Bucket LPWM | 27 | U4 A2/B2 | BTS7960 LPWM |
| Bucket enable | 26 | U4 A3/B3 | BTS7960 R_EN and L_EN, joined |

GPIO32 is now unused on this board. U4 is powered at 5 V: connect ESP32 pins only to its
A side, with DIR tied to its own 5 V VCC. A reversed buffer would put 5 V into the ESP32.

BTS7960: VCC = regulated 5 V, GND = common, B+/B- = protected motor supply. Leave R_IS and
L_IS disconnected and insulated. M+ -> the same-colour wire of both actuators,
M- -> the other wire of both. Test each actuator alone first. If one moves the opposite
way, swap that actuator's two wires before connecting both: two actuators pushing
against each other can bend the bucket. If J/L are both reversed, swap M+ and M-, or set
`BUCKET_SIGN=-1` and reflash.

Both actuators now always get the same power. The firmware cannot trim or stop one alone,
and there is no position or end-limit feedback. Fuse the branch for the two actuators
together, below the limit of the driver and wiring. Stop at once if the bucket racks.
On stop the driver is disabled, so the actuators coast instead of being braked.

### Before connecting a replacement role 2 board

If a role 2 board was damaged, do not connect another until the cause is found. ESP32
GPIO and 3V3 pins must never see more than 3.3 V.

1. Test a bare board on a USB charger, not the Pi. Then disconnect every wire from the socket.
2. With power ON and no ESP32 fitted, measure each socket wire against ground. No signal
   may exceed 3.3 V. The 3V3 wire must read 0 V, because only the ESP32 supplies it.
3. With all power OFF, check that 3V3, 5V/VIN and GND are not shorted to each other.
4. Check that U1 and U2 are SN74LVC245A on 3.3 V. The 5 V SN74AHCT245 parts belong only at U3/U4.
5. Take no power from a Cytron shield's VIN or 5V pin. Use only its PWM, DIR and GND pins.
6. Reconnect one group at a time with motor power off: ground, IMU, U1, U2, U4, then the boom.
   Feel the regulator after each step; disconnect at once if it gets hot.

## MPU-6500 IMU — role 2 I2C

GPIO21 and GPIO22 are reserved on role 2 for I2C:

| MPU-6500 module pin | Role 2 connection |
| --- | --- |
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO21 (IMU_SDA) |
| SCL | GPIO22 (IMU_SCL) |
| AD0 | GND for default address 0x68 |
| CS / nCS, if exposed | 3V3 for I²C mode |
| INT | Leave unconnected; polling does not require it |
| XDA, XCL | Leave unconnected |

Use 3.3 V for this ESP32 connection unless the breakout board explicitly
documents a regulator and level shifting for another input voltage. Tie AD0/SDO
low for the firmware's I²C address 0x68. Firmware checks WHO_AM_I
at register 0x75 for the MPU-6500 value 0x70 before enabling gyro
telemetry. Role 2 reports yaw rate and sample age. Its gyro is configured for
the ±250°/s range, matching the firmware conversion of 131 LSB/(°/s).
The dashboard's camera-navigation mode fuses this yaw rate with encoder motion
and AprilTag pose corrections.

## Camera pan servo — role 2 GPIO13

The optional camera pan mount uses a **positional** PWM servo (270°–360° angular
position control, not an open-loop continuous-rotation servo without angle
feedback) so the camera can turn to fixed AprilTag lookpoints and run
camera-only relocalization sweeps without moving the rover.

| Pan servo wire | Connection |
| --- | --- |
| Signal (orange/yellow/white) | Role 2 **GPIO13** (`PAN_SERVO_PIN`; use a 3.3 V -> 5 V level shifter if your servo requires 5 V logic) |
| V+ (red) | External regulated **5–6 V, >= 2–3 A** supply (never power from ESP32 `3V3`/`5V` or Pi USB) |
| GND (brown/black) | Common GND joined to role 2 GND and external servo supply negative |

- Fit a **10 kOhm pulldown** from role 2 GPIO13 to GND so the signal stays low
  at boot and reset.
- GPIO14 and GPIO32 remain spare on role 2 (GPIO14 has boot-time toggling, so
  keep the servo on GPIO13; GPIO32 is unused after moving the bucket to the
  single BTS7960).
- Leave enough slack in the USB camera cable for the full configured sweep
  (`-90°` left to `+180°` front around `0°` rear, or limit
  `pan_servo_min_us`/`pan_servo_max_us` to avoid twisting).
- Firmware drives 50 Hz, 14-bit LEDC PWM (`500–2500 µs` bounded) via the Pi
  command `P,<epoch>,<seq>,<stamp_ms>,<pulse_us>` and reports
  `panServoPulseUs` as the 23rd CSV field on role 2 telemetry.
- PWM is forced to `0` at boot, on `STOP`, on mode change, and when the
  300 ms USB watchdog trips (`P,` commands do not refresh the watchdog).
  `stopImplements()` does not zero the servo, so camera sweeping still works
  while boom and bucket actuators are disarmed.

## Radio and Pi

See [FLYSKY_CONTROL.md](FLYSKY_CONTROL.md) for the full six-channel mapping,
receiver/buffer pin connections, radio arming sequence and failsafe setup.

- Receiver SERVO iBUS S -> U2 A1; U2 B1 -> **GPIO23 on both boards**.
- U2 SN74LVC245A uses 3.3 V supply. One B1 output fans out to two GPIO inputs.
- Receiver power -> rated regulated supply (existing FS-iA6B setup uses 5 V);
  receiver GND -> common ground. Do not feed its signal directly to ESP32.
- Both boards independently decode CH1 steer, CH2 drive, CH3 boom, CH4 bucket,
  CH5 mode, CH6 arm. Radio STOP/disarm takes priority over USB keyboard.
- USB from wheel board -> Pi USB; USB from excavator board -> another Pi USB.
  UART0 GPIO1/3 stays with each board's onboard USB-UART bridge.
- LiDAR retains its Pi USB adapter; camera retains its Pi CSI/USB connection.

## Power and reset state

Join both ESP32 grounds, buffers, receiver/encoders and all driver grounds.
Route motor current through suitable motor returns, not through ESP32 wires.
Battery -> main fuse -> emergency cutoff -> separately fused driver branches.
The independent cutoff must remove power from every wheel and implement driver.
Motor supply voltage must match each actuator/motor and driver rating.

Fit 10 kOhm pulldowns on every used U3/U4 input and driver PWM/enable input.
Fit 10 kOhm pulldowns from board 2's GPIO18/25/26/27 signals to ground.
A pulldown connects signal-to-ground, not in series with the signal.
Each buffer DIR -> its own VCC, /OE -> GND, and 100 nF across VCC/GND.
Ground unused buffer A inputs and leave unused B outputs open.
Do not join shield regulator outputs to the Pi/USB 5 V supply.

## Build, upload and configure

Use Espressif Arduino core 3.3.4 and **ESP32 Dev Module**, 4 MB flash,
default partition scheme, no PSRAM. Boards with another flash size need
matching build settings. The two sketch wrappers share Controller.h/DualConfig.h.

```bash
./scripts/build_firmware.sh
# Equivalent: ./scripts/build_dual_firmware.sh
```

Artifacts: `build/wheel/` and `build/excavator/`.
Stop the current controller before flashing; its USB ports must be free.
Connect one labeled board at a time initially to identify each port.

```bash
ls -l /dev/serial/by-id/
systemctl --user stop cat-rover.service
./scripts/upload_dual_firmware.sh /dev/serial/by-id/WHEEL_BOARD /dev/serial/by-id/EXCAVATOR_BOARD
# Or one board only:
./scripts/upload_dual_firmware.sh wheel /dev/serial/by-id/WHEEL_BOARD
./scripts/upload_dual_firmware.sh excavator /dev/serial/by-id/EXCAVATOR_BOARD
cp raspberry_pi/config.dual.example.json raspberry_pi/config.dual.json
```

Replace the example paths in `config.dual.json`:

```json
{
  "controller_layout": "dual",
  "controller_port": "/dev/serial/by-id/ACTUAL_WHEEL_BOARD",
  "excavator_port": "/dev/serial/by-id/ACTUAL_EXCAVATOR_BOARD"
}
```

Use distinct actual USB paths. If the boards expose identical by-id names,
use stable `/dev/serial/by-path/` paths or unique udev aliases. Do not select
roles based only on ttyUSB enumeration order. The Pi also verifies each
firmware's role and refuses swapped ports or legacy firmware.

```bash
python3 raspberry_pi/keyboard_drive.py --config raspberry_pi/config.dual.json
```

Open http://127.0.0.1:8080. Release all keys, arm keyboard, then arm excavator.
WASD drives board 1, I/K boom and J/L bucket drive board 2. Release stops;
Space/Escape, lost focus or stale keyboard input stops keyboard control.
`--device` overrides only the wheel port; excavator_port stays explicit.

Each board keeps its own 300 ms USB command watchdog and neutral handshake.
The Pi uses each board's own epoch and timestamp, requires fresh telemetry
from both, and stops keyboard commands to both on a role mismatch, USB error,
stale telemetry or board restart. Physical radio MANUAL remains under the
radio operator's control and its receiver failsafe. Radio run caps remain
10 seconds for radio implements; re-centre to reset. Continuous keyboard holds require fresh commands.

For a boot service after commissioning, copy `scripts/cat-rover.service` to
`~/.config/systemd/user/cat-rover.service`, then run `systemctl --user daemon-reload`
and `systemctl --user enable --now cat-rover.service`. The new template requires
explicit browser arming. Add `--auto-arm` to ExecStart only if persistent
neutral armed readiness is wanted. Do not run two controllers on the same USB ports.

The existing local config.json and installed service are not automatically
switched to unknown new USB devices. The original S3 sketch remains available
with `./scripts/build_firmware.sh legacy-s3` and its legacy wiring guide.


## Temporary wheel-only test

The uploaded wheel controller can be used alone through the single-link Pi
profile, without the excavator board. Stop any running controller service
before starting a second process:

```bash
systemctl --user stop cat-rover.service
python3 raspberry_pi/keyboard_drive.py --config raspberry_pi/config.example.json --device /dev/ttyUSB0 --effort 64
```

Use the actual wheel USB path if it differs. Open http://127.0.0.1:8080,
refresh, release all keys and click Arm keyboard. Excavator controls are
unavailable for this profile. On this Pi, the installed service was temporarily
configured on 22 November for config.wheel-test.json at effort 64 and explicit
arming. While it is running, just use its dashboard; do not launch a duplicate.
Restore the dual service template after both controllers are ready.

## Turn-in-place control

With keyboard armed, hold **Q** for a left pivot or **E** for a right pivot.
Both wheels on the left side receive one signed PWM command and both on the
right side receive the equal opposite command. At current settings the target
is 200 PWM per side. Release W/S first; pivot combined with W/S or Q+E commands
zero wheel motion. Switching from rolling travel to a pivot first sends neutral,
then ramps the opposite side commands. Release stops immediately.

Autonomous heading alignment also uses opposite side commands when a checked
in-place rotation fits. Its state is `TURN_IN_PLACE`; a blocked turn instead
uses the existing checked reverse-clearance recovery or stops. Equal opposite
PWM requests zero net translation but cannot guarantee zero physical drift
without measured wheel-speed feedback and adequate traction.
