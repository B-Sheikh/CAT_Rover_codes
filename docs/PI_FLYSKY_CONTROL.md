# FlySky receiver connected to Raspberry Pi 5

This mode reads six channels at 115200 baud, 8N1 on `/dev/ttyAMA0` and sends
USB keyboard-mode packets to both existing ESP32s. The ESP32 firmware does not
need changing. The Pi and both USB links must stay running. This mode replaces
the keyboard/navigation service while active; only one process owns USB.

## Header connections

Power off before rewiring. Disconnect the old receiver signal wires from both
ESP32 GPIO23 pins. Keep the Pi and ESP32 grounds connected.

| Receiver | Raspberry Pi 40-pin header |
| --- | --- |
| SERVO/iBUS S, **3.3 V logic** | GPIO15 RX, **physical pin 10** |
| GND / minus | GND, **physical pin 6** |
| Receiver positive power | Regulated **5 V** supply; Pi physical pin **2** can supply a small receiver if its power budget permits |

Leave GPIO14 TX (physical pin 8) disconnected. Use the SERVO output, not SENS.
Select non-inverted iBUS, not S.BUS. Receiver power voltage does not establish
signal voltage. A single series resistor is not a voltage converter.

If the actual iBUS logic HIGH is verified as 3.3 V, connect signal to pin 10
directly. If it is verified as 5 V, use signal -> **1 kilohm** -> junction ->
pin 10, plus **1.8 kilohm** from that junction to ground. That produces about
3.21 V from 5 V. Do not use that divider on a 3.3 V signal (it gives only
2.12 V). If signal level is unknown, use the 3.3 V SN74LVC245A buffer described
in FLYSKY_CONTROL.md, with its output connected to Pi pin 10 instead of ESP23.
The Pi GPIO is not 5 V tolerant.

## Enable header UART (administrator step)

On this Pi, `/dev/serial0` currently refers to the separate debug UART10, so
use `/dev/ttyAMA0` explicitly. The following script enables `uart0-pi5`, removes
serial-console entries, disables the UART0 login terminal, and backs up boot
configuration before edits:

```bash
cd /home/fire/CAT_Rover_ESP32
sudo bash scripts/setup_pi_radio_uart.sh
sudo reboot
```

This session could not apply boot changes because sudo requires the user's
password. The radio service is installed but not enabled or started. After
reboot, verify the device and check receiver data with motor power disconnected:

```bash
cd /home/fire/CAT_Rover_ESP32
ls -l /dev/ttyAMA0
.tools/venv/bin/python raspberry_pi/pi_radio.py --monitor
```

The monitor opens only the receiver UART and never opens USB motor controllers.
Expect six values around 1000..2000, fresh=true, and increasing valid_frames.
Zero bytes suggests wiring/power/receiver output; bytes with no valid frames
suggest protocol, signal quality or voltage. Stop the monitor with Ctrl+C.

## Start transmitter control

Configure RF-loss failsafe as CH1–4 centre, CH5 low, CH6 low. Test RF loss with
motor power disconnected: the received channels must change to these values
or freshness must become false. Held valid frames cannot identify lost RF.

```bash
systemctl --user start cat-rover-radio.service
```

Starting this service stops cat-rover.service. View receiver channels and
status at http://127.0.0.1:8080. This page provides an additional Stop button.
It shows Pi receiver data rather than ESP receiver telemetry. In Pi radio mode,
ESP receiver channels stay zero because the receiver is no longer wired there.
Fault 2 while disarmed is allowed; after USB arming both must enter mode 3
without faults before output is sent.

1. Centre CH1–4. CH5 low STOP, CH6 low DISARM.
2. Raise CH6 while keeping CH5 low, then move CH5 to middle MANUAL.
3. Keep axes centred until DRIVING; neutral actuator arming is acknowledged first.
4. CH1 steering, CH2 forward/reverse, CH3 boom (high raises), CH4 bucket (high closes).
5. CH5 low or high, CH6 low, missing frames, USB faults or dashboard Stop disarm.
   Repeat the full low/disarmed sequence to restart after an interruption.

Wheel effort is capped at 200 PWM and actuator effort at 255. Both actuators
and wheels may operate together. Each actuator stops after 10 seconds of
continuous non-neutral input and requires re-centering. A scheduler gap or
receiver timeout over 120 ms clears arming; USB firmware has its own 300 ms
command timeout if the process dies. Physical RF-loss failsafe is still required.
No physical receiver or motor operation was verified by the automated tests.

To return to the normal dashboard:

```bash
systemctl --user stop cat-rover-radio.service
systemctl --user start cat-rover.service
```

Do not enable automatic startup until receiver/failsafe behavior is verified.

## Minimum running effort

Every nonzero wheel, boom and bucket output has an 80 PWM floor; explicit zero
remains zero. USB framing enforces this for Pi commands, and both ESP32 roles
apply it after their output ramps. Navigation uses `minimum_running_pwm: 80`
and `navigation_min_pivot_pwm: 80` in the Pi config and checks candidate paths
at the raised speed before commanding them. This increases the smallest
possible movement; physical positioning accuracy still depends on traction.
