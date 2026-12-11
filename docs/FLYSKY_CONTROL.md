# FlySky six-channel control — dual ESP32 rover

For the alternative receiver connection to the Raspberry Pi 5 header, use
[PI_FLYSKY_CONTROL.md](PI_FLYSKY_CONTROL.md). That mode reads iBUS on the Pi
and forwards USB commands to both ESP32s.

The receiver is the existing FS-iA6B iBUS receiver. Both ESP32s independently
receive all six channels over the single **SERVO iBUS signal**, at 115200 baud.
The channel PWM headers do not need separate GPIO wires.

## Receiver and buffer wiring

Use U2 **SN74LVC245A at 3.3 V** for the iBUS signal. Its inputs tolerate the
receiver signal while its outputs remain at ESP32 logic level. For the standard
20-pin package, verify pin 1/dot orientation on the actual IC:

| Connection | Destination |
| --- | --- |
| Receiver + / B-VCC + | Regulated 5 V receiver supply |
| Receiver − / GND | Common ground |
| Receiver SERVO iBUS S | U2 A1, pin 2 |
| U2 B1, pin 18 | GPIO23 on wheel ESP32 **and** GPIO23 on excavator ESP32 |
| U2 VCC, pin 20 | 3.3 V from one ESP32 |
| U2 GND, pin 10 | Common ground |
| U2 DIR, pin 1 | U2 3.3 V VCC, A → B direction |
| U2 /OE, pin 19 | Ground, outputs enabled |

Place a 100 nF capacitor across U2 VCC/GND. Tie unused A inputs to ground and
leave unused B outputs open. Receiver ground, both ESP32 grounds and all driver
grounds must be joined. Keep the boards' 3.3 V regulator outputs separate;
power U2 from one board only. Do not connect a receiver signal above 3.3 V
directly to ESP32 GPIO23. Use the receiver's SERVO iBUS port rather than its
SENS telemetry connector. Bind the transmitter using AFHDS 2A and select iBUS
output on revisions with a selectable receiver protocol.

## Channel assignment

| Channel | Function | Input action |
| --- | --- | --- |
| CH1 | Steering | Low = left; centre = straight; high = right |
| CH2 | Wheel throttle | Low = reverse; centre = stop; high = forward |
| CH3 | Boom actuator | Low = lower; centre = stop; high = raise |
| CH4 | Both bucket actuators | Low = open; centre = stop; high = close |
| CH5 | Mode, assign a 3-position switch | Low = STOP; middle = radio MANUAL; high = dashboard USB permission |
| CH6 | Arm, assign a 2-position switch | Low = DISARM; high = ARM |

Low/centre/high normally correspond to approximately 1000/1500/2000 us.
CH1–CH4 have a +/-50 us deadband. In the usual Mode 2 stick assignment,
CH1/CH2 are right-stick horizontal/vertical and CH4/CH3 are left-stick
horizontal/vertical. The CH3 throttle stick may not spring to centre: return
it manually to mid travel to stop the boom. Check transmitter channel display
and reversals so the measured channel directions match the table. CH5 and CH6
must actually be assigned to the two chosen switches in the transmitter's
auxiliary-channel menu.

## Start radio control

1. Set CH5 to STOP and CH6 to DISARM. Centre CH1–CH4, including boom/bucket.
2. Raise CH6 to ARM while **keeping CH5 at STOP** for a moment.
3. Move CH5 to its middle MANUAL position. Both controllers require centred
   axes before entering MANUAL.
4. CH2 drives and CH1 steers simultaneously. With CH2 centred, CH1 pivots in
   place. CH3 and CH4 independently operate boom and bucket; return each to
   centre to stop. Wheel effort is capped at 200 PWM, actuators at 255 PWM.
5. CH5 STOP or CH6 DISARM stops every motor. The physical motor-power cutoff
   remains independent of the receiver and software.

Fresh receiver packets are required for all six channels; after 120 ms without
valid channel updates radio outputs stop. Radio actuator holds are bounded at
10 seconds, allowing the commissioned 3.3-second bucket movement. Re-centre the
relevant actuator channel to clear that hold limit. USB timed actuator sequences
keep their own existing command supervision.

Set receiver RF-loss failsafe to **CH5 STOP, CH6 DISARM, CH1–CH4 centre**.
Some receivers continue serial frames with held channel values after radio loss,
so serial freshness alone cannot detect that condition. Verify RF-loss behavior
with motor power disconnected before using the rover on the ground.

## Dashboard handoff

Centre all four axes and use CH5 high with CH6 ARM to permit dashboard USB
control. The manual-only firmware waits stopped until an explicit browser arm
or navigation start; it does not flag missing encoders as a setup fault in this
permission position. Physical STOP/DISARM retains priority; switching CH5 to
MANUAL takes control back through the neutral interlock. Receiver radio MANUAL
works without the Pi or a browser, provided both boards are powered.

Motor-driver and encoder connections remain in [DUAL_ESP32_WIRING.md](DUAL_ESP32_WIRING.md).

Sources: [FlySky FS-iA6B specifications](https://www.flysky-cn.com/ia6b-canshu)
and [TI SN74LVC245A datasheet](https://www.ti.com/lit/ds/symlink/sn74lvc245a.pdf).
