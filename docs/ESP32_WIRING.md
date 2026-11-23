> **Legacy single ESP32-S3 setup.** For the new two-board system, use
> [DUAL_ESP32_WIRING.md](DUAL_ESP32_WIRING.md). Do not mix the pin maps.

# ESP32-S3 N16R8 wiring - 24 October 2026

Target: ESP32-S3-WROOM-1 N16R8 on a DevKit-style carrier. All numbers are
**GPIO numbers**, not header positions. The exact carrier revision is not
confirmed: check that all listed pins are exposed and have no conflicting
onboard circuitry. Disconnect old controller wires and motor power first.

## Voltage buffers and reset state

Never connect 5 V encoder/receiver signals directly to 3.3 V S3 GPIO.
Use two **SN74LVC245A** at 3.3 V for nine incoming signals, and two
**SN74AHCT245** at regulated 5 V for sixteen outgoing signals. Do not substitute
74HC245 or a bidirectional I2C level shifter.

Verify the exact 20-pin 245 pinout: VCC=20, GND=10, DIR=1, /OE=19;
A1..A8=2..9, B1..B8=18..11. Set DIR to its own VCC (A-to-B), /OE to GND,
and fit 100 nF supply decoupling at every IC. Breakout labels may differ.
Ground unused A inputs and leave unused B outputs open. Never join outputs.

- U1/U2 SN74LVC245A: VCC=S3 3V3, GND=common. A side accepts confirmed 0-5 V
  encoder/receiver outputs; B side connects to S3.
- U3/U4 SN74AHCT245: VCC=regulated 5 V, GND=common. A side receives S3;
  B side connects to driver logic.
- Fit 10 kOhm pulldowns on EVERY used U3/U4 A input and driver PWM/enable
  input for zero drive at reset/disconnection. Verify power-off isolation,
  power sequencing and USB/regulator backfeed with motors disconnected.

[TI SN74LVC245A](https://www.ti.com/product/SN74LVC245A) accepts inputs up to
5.5 V at 3.3 V supply; [SN74AHCT245](https://www.ti.com/product/SN74AHCT245)
provides TTL-compatible inputs for the 3.3-to-5 V output path.

## Encoders - optional, disabled in the current manual profile

MANUAL_ONLY=true and ENCODERS_ENABLED=false are delivered. No encoder wiring,
counts-per-revolution measurement or wheel-size calibration is needed for
manual driving. No encoder interrupts are attached; telemetry counts remain
zero. Existing correctly level-shifted wires may remain, or disconnect and
insulate them with power off. GPIO4-11 remain reserved for encoders; bucket channel 2 now uses GPIO48. The instructions below apply only if feedback is
restored for AUTO.

Wheel order FL, RL, FR, RR

Confirm the exact motor connector/output circuit; never identify wires by
colour. For the previously specified OE-37: Hall VCC=regulated 5 V, Hall
GND=common. Motor power leads go only to driver outputs.

- FL A -> U1 A1; U1 B1 -> GPIO4.
- RL A -> U1 A2; U1 B2 -> GPIO5.
- FR A -> U1 A3; U1 B3 -> GPIO6.
- RR A -> U1 A4; U1 B4 -> GPIO7.
- FL B -> U1 A5; U1 B5 -> GPIO8.
- RL B -> U1 A6; U1 B6 -> GPIO9.
- FR B -> U1 A7; U1 B7 -> GPIO10.
- RR B -> U1 A8; U1 B8 -> GPIO11.

For confirmed open-collector outputs, fit 4.7 kOhm pullups to 5 V on the
encoder/U1 A side, accounting for existing pullups. No 5 V pullup on the S3
side. A 12/24 V signalling encoder needs a different interface.
Firmware counts A CHANGE and samples B: **x2 decoding**. Measure counts over
several complete output-wheel turns; 600 counts and 0.12 m diameters are
placeholders. Update firmware and Pi config. ENC_SIGN corrects encoder
polarity; MOTOR_SIGN corrects motor polarity. Verify both separately.

## Front BTS7960 modules

One complete RPWM/LPWM module per front motor:

- GPIO12 -> U3 A1; U3 B1 -> FL RPWM.
- GPIO13 -> U3 A2; U3 B2 -> FL LPWM.
- GPIO14 -> U3 A3; U3 B3 -> FR RPWM.
- GPIO15 -> U3 A4; U3 B4 -> FR LPWM.
- GPIO1 -> U4 A1; U4 B1 -> FL R_EN.
- GPIO2 -> U4 A2; U4 B2 -> FL L_EN.
- GPIO39 -> U4 A3; U4 B3 -> FR R_EN.
- GPIO40 -> U4 A4; U4 B4 -> FR L_EN.

Both modules VCC=regulated 5 V, GND=common. Each B+ receives fused,
E-stop-switched motor power, B- motor return, M+/M- its own motor.
Leave R_IS/L_IS insulated. Do not tie enables to 5 V or join enable wires.
Both enables on a module are HIGH only while driving that wheel; STOP puts
all four LOW. External JTAG cannot simultaneously use GPIO39-42.

## Rear Cytron SHIELD-MD10

Use two separate single-channel shields; never stack Arduino headers onto
S3 headers. Selector D-numbers are Arduino labels, not S3 GPIO numbers.

- Rear left: select PWM D3, DIR D4. GPIO16 -> U3 A5 -> U3 B5 -> D3;
  GPIO17 -> U3 A6 -> U3 B6 -> D4.
- Rear right: select PWM D9, DIR D12. GPIO18 -> U3 A7 -> U3 B7 -> D9;
  GPIO21 -> U3 A8 -> U3 B8 -> D12.
- Each motor output pair goes to its own motor. Each POWER+ receives fused,
  E-stop-switched motor supply; POWER- goes to motor return. Grounds common.
- Supply a documented 5 V logic header only if required by the exact revision;
  do not parallel regulator outputs. No motor voltage on logic headers or S3.

Verify selector-to-header continuity. See [Cytron references](https://github.com/CytronTechnologies/CytronMotorDriver).

## FS-iA6B receiver / FS-i6 transmitter

- Receiver **SERVO iBUS S** -> U2 A1; U2 B1 -> **GPIO41**.
- Receiver + -> regulated 5 V receiver supply; - -> common GND.
- UART2 is RX-only, 115200 baud, 8N1, non-inverted. No TX wire required.
- Use SERVO, not SENS telemetry, PPM or individual PWM channel outputs.
- Bind to FS-i6 and follow [radio setup/failsafe](FS_I6_TELEOP.md).

CH1 steering, CH2 centred forward/reverse, CH5 SwC mode, CH6 SwD arm.
GPIO41 here is routed UART2 RX, not UART0 TX.

## Boom SHIELD-MD10 and dual-actuator bucket SHIELD-MDD10

The boom driver is now configured as SHIELD-MD10, with its **PWM selector on
D9** and **DIR selector on D12**. These D-numbers are labels on the boom shield,
not ESP32 GPIO numbers. Make these changes with motor power disconnected.

- ESP32 **GPIO3** -> U4 A8; U4 B8 -> boom shield header **D9 (PWM)**.
- ESP32 **GPIO42** -> U4 A5; U4 B5 -> boom shield header **D12 (DIR)**.
- Move the boom shield PWM selector jumper to **D9**, DIR selector jumper to
  **D12**. Verify continuity from each selected header to its signal input.
- Do not connect ESP32 GPIO9/GPIO12 for these shield labels; those GPIOs
  already have rover assignments. Do not stack Arduino shield headers onto
  ESP32 headers.
- Fit the specified 10 kOhm pulldowns at the buffer inputs and driver PWM input.
  PWM must be LOW during reset/disconnection. Never strap the PWM input HIGH.
- Boom firmware now uses **sign-magnitude PWM/DIR**: GPIO42 is a digital
  direction signal, GPIO3 carries 1 kHz, 8-bit speed PWM and is zero at stop.
  It no longer sends the previous MD10C locked-antiphase waveform to DIR.
- Connect the boom motor/actuator wires to that shield's two motor outputs.
  POWER+ receives fused, E-stop-switched motor power; POWER- goes to common
  motor return. Supply logic according to the exact shield revision.

The bucket now has two separate linear actuators on a **SHIELD-MDD10**.
Remove the old L298N signal connections. Set its selector jumpers as follows:

| Function | Shield selector/header | ESP32 connection |
| --- | --- | --- |
| Bucket channel 1 PWM | PWM1 **D3** | GPIO47 -> U4 A6/B6 -> D3 |
| Bucket channel 1 DIR | DIR1 **D4** | GPIO38 -> U4 A7/B7 -> D4 |
| Bucket channel 2 PWM | PWM2 **D10** | GPIO48 -> D10 directly, 10 kOhm pulldown to GND |
| Bucket channel 2 DIR | DIR2 **D12** | GPIO38 directly -> D12 (or the same U4 B7 as DIR1) |

Channel 2 has moved from PWM2 D6 / DIR2 D7 to **PWM2 D10 / DIR2 D12**.
With motor power off, move both the signal wires and the Motor 2 selector
jumpers to the new positions. GPIO48 and GPIO38 stay the ESP32 outputs;
shield header selection is physical and does not require reflashing.
After the earlier signal test, restore GPIO47 to channel 1 D3 and connect
GPIO48 only to channel 2 D10. Never join GPIO47 and GPIO48.

These D-labels belong to the **bucket shield**, separate from the boom shield.
Do not connect ESP32 GPIO3/6/7 for these labels. Verify the selector labels on
this SHIELD-MDD10 revision and continuity to the respective PWM/DIR inputs.
GPIO48 is dedicated to bucket channel 2 PWM. GPIO4 stays reserved for FL
encoder A. If you fitted the previous GPIO4 PWM2 wire, move it to GPIO48.
The SHIELD-MDD10 accepts logic HIGH from 1.5 V, so its PWM2 input accepts the
ESP32's direct 3.3 V output; never connect shield 5 V to GPIO48.

- Bucket actuator 1 -> **M1A/M1B** (channel 1, up to 100% duty).
- Bucket actuator 2 -> **M2A/M2B** (channel 2, up to 100% duty).
- GPIO47 carries 1 kHz PWM1. GPIO48 independently carries 1 kHz PWM2 at
  `BUCKET2_PWM_PERCENT=100` of channel 1's applied duty, in either direction.
  Full command is 255/255 on both channels.
- GPIO38 is shared digital DIR, LOW for J and HIGH for L with `BUCKET_SIGN=1`.
  Both PWM signals go LOW before direction changes, on release, disarm or
  watchdog expiry. PWM LOW requests brake according to the driver truth table.
- Keep **M1 and M2 output terminals separate**; each actuator uses its own pair.
  With power off, swap just one actuator's two motor leads if a short unloaded
  test shows opposite mechanical travel. Both must extend/retract together.
- Connect VB+ to fused, E-stop-switched motor power rated for both actuators;
  VB- and ESP32 GND share a common return. Stay within both actuator ratings
  and the shield's 7–30 V operating range. Do not join its 5 V regulator output
  to the Pi/ESP32/external 5 V supply; follow the manual's 5 V solder-link rules.
- This is open-loop duty balancing, **not position synchronization**. Half duty
  does not guarantee half RPM or matched travel under changing load. Tune
  `BUCKET2_PWM_PERCENT` (1..100) from measured travel; there is no skew sensor
  or automatic correction. Check unloaded and stop if the bucket racks.

Source: [Cytron SHIELD-MDD10 datasheet and selector layout](https://cdn.robotshop.com/media/c/cyt/rb-cyt-273/pdf/cytron-10a-7-30v-dual-channel-dc-motor-driver-shield-datasheet.pdf).

- Supply drivers through separate protected, E-stop-switched motor branches;
  keep logic grounds common. Do not parallel module regulator outputs.
- Retain normally-closed hardware end limits with suitable reverse escape,
  an emergency motor-power cut and mechanical load holding. Firmware has no
  implement position/limit feedback. Driver/current protection must suit the
  real actuator and motor stall current.

EXCAVATION_ENABLED=true. Keyboard arming is separate (R/button), I/K boom and
J/L bucket. Boom and bucket now default to 255/255 PWM, with firmware limits of 255,
as requested by the user. Both CLI effort settings accept 1..255.
Keyboard holds continue while USB commands remain fresh, with 120 ms reversal
pauses. Radio implements retain two-second continuous-command limits requiring
neutral to reset. Radio CH3/CH4 also control implements,
only with physical CH5 middle and CH6 armed.

See the [Cytron-authored SHIELD-MD10 manual](https://cdn.robotshop.com/media/c/cyt/rb-cyt-116/pdf/shield-md10_user_s_manual_rev_2_-_google_docs.pdf)
and [Cytron PWM/DIR examples](https://github.com/CytronTechnologies/CytronMotorDriver).

## E-stop, supplies, Pi and peripherals

- GPIO48 is bucket channel 2 PWM. No E-stop auxiliary contact or pullup connects to the S3.
  Keep the independent power-rated emergency contactor interrupting ALL
  motor supplies. Firmware does not sense its position.
- Battery -> main fuse -> motor emergency contactor -> individually protected
  drivers. Size fuses/wires/contactor from measured stall current and ratings.
- Keep S3 and receiver on independent regulated power if MANUAL must survive
  Pi failure. Use board-approved regulated 5 V input, never raw battery.
  Confirm USB/VIN isolation before using both supplies; do not parallel regulators.
- Pi USB -> native S3 USB connector for native CDC build, or USB-UART connector
  for CDC-disabled build. Keep GPIO19/20 for native USB, GPIO43/44 for UART0.
- A1M8 connects to Pi USB adapter; camera connects to Pi CSI/USB. PZEM-015
  remains a standalone display, with no S3 UART/ADC connection.
- With PZEM negative shunt, all driver/logic/Pi returns belong on the load side;
  battery negative reaches load GND only through shunt. Avoid USB bypass paths.
- Suppress brush noise; route twisted motor wires away from encoder/iBUS wires.

## GPIO3, GPIO38 and GPIO48 carrier checks

All photo signal assignments are preserved. GPIO3 is added for boom PWM
inhibit. The former GPIO48 auxiliary E-stop input is removed; GPIO48 now
outputs bucket channel 2 PWM.
The independent emergency contactor must remove power from ALL drive and
excavation motors; software inhibition is an additional layer.

GPIO3 is deliberately used with an external 10 kOhm pulldown. It is the
JTAG-source strapping input, not the boot-mode or flash-voltage selector.
Use normal factory eFuse settings; do not burn eFuses or attach external JTAG
on GPIO39-42. Verify boot/reset/download with motor power removed. No RGB,
NeoPixel, external JTAG or other library may claim these assigned pins.
See [Espressif JTAG source selection](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-guides/jtag-debugging/configure-other-jtag.html).

GPIO38 is RGB LED DIN on some DevKitC revisions and is now bucket DIR.
GPIO48 is RGB LED DIN on other revisions and now outputs bucket channel 2 PWM.
[Espressif carrier documentation](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-devkitc-1/user_guide_v1.1.html)
describes the GPIO38/GPIO48 RGB LED revision difference.
An LED DIN is an additional input load; verify the actual carrier schematic,
voltage levels and absence of any external output driving these GPIOs.
Isolate the LED data connection if it distorts the signals. Never run onboard
LED code on GPIO38 or GPIO48, which belong to bucket control. No E-stop GPIO wiring is needed.
The exact carrier-board model/headers still require confirmation before wiring.

GPIO0/45/46 remain unused boot straps. GPIO26-37 remain reserved for module
memory; GPIO35-37 are octal PSRAM. GPIO22-25 do not exist on S3. GPIO19/20
remain native USB; GPIO43/44 remain UART0. No added controller/IO expander
is required. The added GPIO3 boom-enable connection remains required.
See [Espressif pin restrictions](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/schematic-checklist.html).

## USB keyboard profile in CAT_Rover_ESP32

This project retains the GPIO map above and adds KEYBOARD mode over native USB.
Use `raspberry_pi/keyboard_drive.py` and the focused browser WASD page; see
[the operating guide](START_AND_TROUBLESHOOT.md). HARDWARE_CONFIRMED still gates
outputs. The manual profile leaves encoder interrupts disabled; keyboard motion needs
neither encoder calibration nor a receiver. Excavator control now requires
separate keyboard arming (R/button), with I/K boom and J/L bucket. Default
efforts are now 255/255 PWM for both boom and bucket. Keyboard key release stops
motion immediately; the two-second continuous-command cap applies to radio.
When valid radio frames are present, STOP/disarm wins and physical MANUAL can
take over through its neutral interlock. Select CH5 high/CH6 armed to permit
keyboard. GPIO48 is bucket channel 2 PWM; no E-stop input has been reintroduced.
