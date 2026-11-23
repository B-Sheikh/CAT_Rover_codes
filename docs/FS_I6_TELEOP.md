# FS-i6 / FS-iA6B radio profile

For the dual classic ESP32 setup, route buffered SERVO iBUS to GPIO23 on
both boards. For the retained single S3 setup only, use GPIO41. Verify the
transmitter's channel monitor: CH1 steering and CH2 centred throttle should
read approximately 1500 at neutral. CH5/SwC selects low STOP, middle MANUAL,
high AUTO/dashboard permission; CH6/SwD arms at >=1700. Confirm channel mapping
on your particular transmitter before enabling motor power.

With wheels raised, establish CH5 STOP with CH6 armed and centred sticks,
then select MANUAL. Test neutral, direction and disarm at low effort. Configure
receiver failsafe to CH5 STOP and CH6 DISARM, and verify actual telemetry and
motor stopping after transmitter power loss. A receiver can keep sending
plausible held values after RF loss, so the UART timeout alone cannot detect
that condition. Use your transmitter/receiver documentation to set failsafe.

The firmware stops radio motion after 120 ms without valid iBUS frames. A live
radio STOP/disarm overrides USB keyboard; CH5 high and CH6 armed permit it.
Radio MANUAL transfer requires neutral. If USB keyboard is armed without a
radio, disconnecting a radio is not a keyboard stop control: use the keyboard
stop or physical power E-stop. The emergency contactor must work independently
of the transmitter, Pi and controller.

With EXCAVATION_ENABLED=true only after hardware commissioning, CH3 and CH4
operate boom/bucket in physical MANUAL. Keep those sticks neutral during
arming; normally-closed end limits and mechanical load holding are required
as specified in ESP32_WIRING.md.
