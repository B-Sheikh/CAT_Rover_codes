# S3 and keyboard validation — 24 October 2026

## Persistent boot keyboard readiness — 26 October 2026

The user explicitly requested that wheels and excavator arm when the Pi starts
and remain ready until disabled from the terminal. Installed and enabled
`~/.config/systemd/user/cat-rover.service` from `scripts/cat-rover.service` and
enabled lingering for user fire (verified Linger=yes). No root service or
firmware change was required. The service runs the venv dashboard with
`--auto-arm`, retries missing USB and restarts on controller connection failure.

Persistent mode requests KEYBOARD and separately completes a neutral excavator
handshake. Standby holds empty keys and zero output. A focused fresh dashboard
can automatically claim the initial neutral session, preserving both arms.
Browser loss stops output and returns to neutral startup readiness. A stopped
browser must explicitly reclaim or reload; it does not silently resume after
Stop/focus loss. Normal CLI operation without --auto-arm keeps manual arming.
Autonomous controls can yield idle keyboard standby to avoid competing owners.
Hardware faults and receiver stop still take priority.

The physical S3 again enumerated without telemetry. The new bounded startup
wait/reset recovered it before arming. A subsequent service restart completed
successfully. Final actual HTTP status verified armed=true, ready=true,
startup_armed=true, mode KEYBOARD, fresh telemetry, implements_armed=true and
implements_ready=true; wheel PWM [0,0], boom/bucket requests and readbacks zero.
No nonzero physical movement commands were issued. Boot enablement and
lingering were checked; a full Pi reboot was not performed.

- **155 tests passed, two optional camera skips**. New tests cover boot neutral
  handshakes for both arms, prolonged empty standby, neutral-only browser
  takeover, subsequent wheel/bucket input with fakes, heartbeat-loss stop and
  standby recovery, hardware rejection and silent-controller startup reset.
- Python compileall, dashboard JavaScript compilation in V8 and systemd unit
  verification passed.
- Stop/disarm: `systemctl --user stop cat-rover.service`.
- Disable now and future boots: `systemctl --user disable --now cat-rover.service`.
- Restore: `systemctl --user enable --now cat-rover.service`.

## Reproduced physical no-route failure — 25 October 2026

The user reported the turn changes still failed and confirmed the nearby left
return was an external obstacle. Captured live status showed MONITOR ready=true,
152 returns, scan age about 0.228 s and CURRENT_FOOTPRINT_NOT_CLEAR. Occupied
cell centres lay about [-0.019,0.252] and [-0.020,0.302] m relative to the rover;
the live nearby return was about [-0.006,0.285] m. There were no unknown cells
under the chassis. This identifies a clearance/map failure rather than a small
path-following error or stale scan.

Continuous footprint checks now retain and test conservative bounds enclosing
the actual measured points within occupied cells, with the existing 3 cm margin.
Unmeasured occupied cells retain full-cell quantization padding. Lattice checks
remain conservative; an observed straight prefix of up to 0.5 m can leave a
tight turning position when it reduces goal distance by at least 0.1 m. Old
obstacle cells clear only after three consecutive scans explicitly observe
through them, with hits dominating free rays within each scan and blind scans
resetting the clearing count. No obstacle was classified as chassis or hidden.

The wheel firmware also no longer disables front enables or clears active PWM
on every same-direction update. Stop, inactive-leg clearing, direction changes,
reversal pauses and watchdogs remain enforced.

- Replaying the captured real scan now produced pose_clear=true and a checked
  straight prefix about 0.5 m toward the retained goal, with all 152 external
  returns included.
- **150 tests passed, with two optional camera skips**; compileall passed.
  Added regressions cover actual hit geometry near a 5 cm cell boundary,
  rejecting a genuinely closer hit, forbidden pivot sweep, clearance prefixes,
  three-scan obstacle clearing, hit dominance, blind sectors and interrupted
  observations. The firmware harness checks steady wheel PWM/enables.
- ESP32-S3 build: 333,995 bytes program, 22,000 bytes static RAM. Uploaded to
  A0:F2:62:E2:E9:34; every flashed-data hash verified.
- Restarted the actual dashboard. Its HTTP interface accepted a 1 m forward
  preview and returned reachable=true with a route reaching about [1.025,0.025]
  m, ready=true, 156 returns, scan age about 0.259 s and
  VALIDATED_PREVIOUS_ROUTE. This verifies a physical-scan route preview, not
  physical travel. Controller stayed STOP/disarmed, wheel PWM [0,0]. Cleared
  the diagnostic goal and reset the stopped map; no nonzero physical commands
  were sent. The operator must reselect the destination after refresh.

## Turn continuity and recent-route recovery — 25 October 2026

Small path deviations previously lost cached-route recovery beyond two grid
cells (10 cm in the local profile); an unsuccessful plan then discarded the
only stored route. Recovery now retains up to four routes for the same goal
and checks a rejoin within 35 cm (or two cells on coarser grids). A candidate
bridge, remainder and swept corner poses must pass the latest map. History
survives a temporary blockage but cannot authorize crossing it. Goal changes
and map resets invalidate the old history.

Valid recent routes are preferred over similar new plans to reduce heading
jitter. Materially shorter routes or plans extending observed progress can
replace them. Nearby corners may be shortened only after a full observed-space
check. The collision checker now tries slower arcs preserving curvature before
gentler steering or pivot fallback; measured-motion braking checks still apply
to every candidate. No stale pose or stale nonzero command is reused.

- **145 tests passed, two optional camera skips**, and Python compileall passed.
  Seven new regressions cover 16 cm lateral rejoin, large-deviation rejection,
  history after temporary blockage, plan jitter, shortcut clearance, slower
  checked arcs and closed-loop turning with unequal wheel response.
- The simulated turn to [0.2,0.8] m completed in 61 scan steps with no BLOCKED
  state, ending about 0.173 m from the goal (inside the configured 0.18 m
  tolerance). This exercises simulated LiDAR registration and actual controller
  logic; it does not validate physical turning under load.
- Restarted the physical dashboard. A first restart raced the preceding
  process's USB shutdown; after closing it fully, the final restart acquired
  USB successfully. Live status: STOP/disarmed, fresh ESP32 telemetry, wheel
  PWM [0,0], MONITOR ready=true, 145 LiDAR points, scan age about 0.196 s and
  cruise 0.234 m/s. The new map has no destination. No nonzero physical motor
  commands were sent and no firmware upload was needed.

## Faster autonomous cruise profile — 25 October 2026

At the user's request, local `config.json` cruise increased from 0.156 to
0.234 m/s (50 percent). Acceleration increased from 0.25 to 0.30 m/s², within
the existing braking bound. The existing 0.25 m/s wheel-speed bound, 64/255
autonomous PWM ceiling, turn smoothing, stopping checks and freshness limits
are unchanged. The example configuration retains its lower commissioning
defaults. Straight steady effort changes from about 40/255 to 60/255; actual
ground speed depends on the commissioned open-loop PWM scale and load.

- All **138 tests passed, with two optional camera skips**. Motion-control
  tests now exercise 0.234 m/s cruise, 60/255 steady PWM, acceleration and
  wheel limits, smooth turns and immediate collision/arrival stops at the
  higher requested cruise. Python compileall passed.
- Validated and replayed the actual local configuration through SmoothFollower:
  settled wheel requests were [0.234,0.234] m/s and PWM [60,60].
- Restarted the dashboard and connected the physical mapper. Live status
  confirmed cruise_mps=0.234, MONITOR ready=true, 159 scan points and scan age
  about 0.245 s. Controller remained STOP/disarmed, wheel PWM [0,0], no goal.
  No nonzero physical commands or firmware upload were needed for this change.

## Continuous excavator keyboard holds — 25 October 2026

The bucket's intermittent held-key operation included a firmware-enforced
two-second run cutoff. Keyboard implements now continue while fresh held-key
commands arrive; the existing 250 ms browser-input and 300 ms firmware-command
watchdogs, neutral arming, key release, STOP and reversal pause remain active.
Radio implements retain their two-second cap and neutral reset.

Implement PWM rise is now 16 counts per 20 ms, reaching full duty in 320 ms
after any reversal pause. Same-direction updates no longer write zero PWM
before rewriting the requested duty. Direction changes still stop PWM before
switching the boom direction or bucket PWM pin. Both requested efforts remain
255/255; software cannot increase duty above full scale.

- Full suite: **138 tests passed, two optional camera skips**. The real-sketch
  host harness verifies sustained USB holds beyond two seconds, retained radio
  cutoff, faster full-duty ramp, no intermediate zero writes during steady
  holds, reversal, release and command-loss stopping.
- Python compileall and dashboard JavaScript compilation in V8 passed.
- ESP32-S3 build: 333,963 bytes program, 22,000 bytes static RAM. Uploaded to
  the connected A0:F2:62:E2:E9:34 controller; all flashed hashes verified.
- Restarted the dashboard. Live status: fresh telemetry, STOP/disarmed,
  implements enabled, boom/bucket effort 255/255, both measured peripheral
  duty readbacks zero. No nonzero physical motor commands were issued; loaded
  actuator speed and continuous operation need an operator check.

This record supersedes the classic ESP32 build record. The target is
ESP32-S3-WROOM-1 N16R8 with the GPIO assignments from the supplied wiring guide.

## Software checks

- Final unittest run: **48 tests, OK, 2 optional OpenCV tests skipped**.
- Espressif Arduino core **3.3.4**, ESP32S3 Dev Module, QIO 16 MB flash,
  OPI PSRAM, hardware CDC/JTAG with CDC On Boot enabled compiled successfully.
  The delivered manual profile uses **332,363 bytes flash / 21,960 bytes static RAM**.
  A separate temporary build with HARDWARE_CONFIRMED, CALIBRATION_CONFIRMED,
  ENCODERS_ENABLED and EXCAVATION_ENABLED true, and MANUAL_ONLY false, also
  compiled: **335,971 bytes flash / 22,584 bytes static RAM**. The checked-in
  confirmation/profile flags were not changed for that build.
  Binaries for the delivered profile are in `build/esp32s3/`; build with
  `./scripts/build_firmware.sh`. These binaries keep the hardware gate disabled.

- Python unittest suite covers protocol CRC/bounds, odometry, navigation,
  checkpoint mapping/recovery, S3 pin restrictions, and USB keyboard control.
- Keyboard checks cover combined keys, neutral mode entry, release to zero,
  stale browser input, stale USB telemetry, ESP32 restart, mode/epoch changes,
  explicit re-arming, multiple browser ownership, HTTP authentication,
  malformed input, and rejecting packets overtaken by stop.
- Host C++ tests execute the actual firmware with GPIO/UART/time fakes in
  three configurations: delivered hardware gate disabled, commissioned manual
  wheels, and commissioned optional implements. They check zero handshake,
  duplicate/stale/wrong-mode commands, release stopping, reversal delay,
  timeout, radio STOP/disarm and manual takeover, receiver loss, AUTO lockout,
  implement run limits, neutral reset and dynamic bucket PWM routing.
- Real POSIX pseudoterminal tests exercise SerialLink's background reader,
  corrupt/overlong frame recovery, keyboard framing, and exclusive device
  ownership. They open no physical serial device.
- A headless Chromium run against fake controller telemetry verified held W
  for longer than a keyboard repeat delay, W+D, releasing D/W, A pivot,
  Space stop, explicit re-arm and window blur disarm. The reproducible check is
  `tests/browser_keyboard_check.py` (requires Chromium and websocket-client;
  its isolated headless browser disables local-network permission checks to
  avoid prompts in automated localhost navigation).
- Python sources passed compileall, and shell helpers passed `bash -n`.

Run automated checks from the project root:

```bash
python3 -m unittest discover -s tests -v
python3 -m compileall -q raspberry_pi tests gazebo
# Optional real browser check, with websocket-client installed in this environment:
.tools/venv/bin/python tests/browser_keyboard_check.py
```

## Hardware boundaries

The Pi enumerated an Espressif USB JTAG/serial device at `/dev/ttyACM0` with
by-id suffix `A0:F2:62:E2:E9:34-if00`. Enumeration does not identify the loaded
application, prove the complete carrier-board variant, or validate motor wiring.
During the initial software checks no motor command or firmware upload was
sent. The later user-requested upload and boot check are recorded below.

The initial delivered firmware kept HARDWARE_CONFIRMED=false, CALIBRATION_CONFIRMED=false,
MANUAL_ONLY=true, ENCODERS_ENABLED=false and EXCAVATION_ENABLED=false. The
keyboard app requires explicit operator arming and a commissioned firmware
hardware gate. AUTO still requires restored/calibrated encoders and separate
Pi confirmation. Implement outputs remain inhibited in keyboard mode.

Physical PWM polarity, levels, motor directions, reset behavior, load holding,
end limits, receiver failsafe, timeout stopping distance and electrical isolation
still require commissioning. Host tests and compiler success cannot validate
these properties. No E-stop position feedback is wired to the S3.

Gazebo's world/bridge remains a separate navigation simulation. Its Python
conversions/XML structure are tested; its C++ plugin and physics run were not
validated on this Pi during this change. The two camera tests are optional and
skip when OpenCV is unavailable.

## Physical upload and boot check — 24 October 2026

At the user's explicit request, the delivered native USB manual build was
uploaded using Arduino CLI/esptool 5.1.0. The connected chip reported ESP32-S3
revision v0.2, embedded 8 MB PSRAM, MAC a0:f2:62:e2:e9:34. Bootloader, partition
table, boot_app0 and application writes all passed esptool hash verification.
The device reset and delivered five CRC-valid telemetry packets with increasing
uptime. All reported mode STOP, fault 4 (the delivered HARDWARE_CONFIRMED=false
gate), zero encoder counts and no receiver frames. No drive commands were sent.
This verifies upload and application/USB boot, not motor operation or wiring.

## Hardware confirmation enabled and uploaded — 24 October 2026

At the user's explicit request, HARDWARE_CONFIRMED was changed to true. Other
profile gates remain unchanged: CALIBRATION_CONFIRMED=false, MANUAL_ONLY=true,
ENCODERS_ENABLED=false, EXCAVATION_ENABLED=false. The rebuilt native USB manual
firmware uses 332,775 bytes flash and 21,960 bytes static RAM. Upload succeeded
and all written regions passed esptool hash verification. Five CRC-valid
telemetry packets confirmed increasing uptime after reset. Latest boot status:
`mode=0`, `fault=2`, RC `(0, 0, 0, 0)`, counts `(0, 0, 0, 0)`.
No drive commands were sent. With no receiver frames, STOP/fault 2 is expected;
USB keyboard can be armed independently. The hardware gate is now enabled,
while physical motor operation remains untested. The seven relevant firmware
and S3/Gazebo regression tests passed after making the gate configurable in
the test fixtures.

## Full wheel PWM enabled and uploaded — 24 October 2026

At the user's request, MAX_PWM and MANUAL_MAX_PWM are now 255/255. Keyboard
protocol validation accepts +/-255, and the Pi keyboard app defaults to 255
with an optional --effort range of 1..255. The firmware hardware gate remains
true. Radio/USB stopping, command watchdogs, reversal pauses and PWM ramping
are retained. AUTO, encoder feedback and implements remain disabled in the
current manual profile; their calibration/commissioning settings were not
changed. This is maximum wheel PWM effort, not measured vehicle speed.

All 49 Python tests passed (two optional OpenCV tests skipped), including
execution of real firmware with simulated GPIO showing all four wheels reach
255 in forward/reverse keyboard control and at full radio throttle, and stop
on release/disarm. The rebuilt firmware uses 332,771 bytes flash and 21,960
bytes static RAM. Native USB upload succeeded and flashed data hashes verified.
Five CRC-valid telemetry packets after reset had increasing uptime. Latest
status was `mode=0`, `fault=2`, RC `(0, 0, 0, 0)`. No drive commands
were sent to the physical rover, and loaded maximum-speed operation has not
been physically tested.

## Operator front/rear orientation corrected — 24 October 2026

The user reported W drove backward and S drove forward. MANUAL_FORWARD_SIGN=-1
now reverses translation for both USB keyboard and radio MANUAL. Keyboard side
commands are swapped and negated in firmware so pivots and combined-key yaw
retain their direction. Driver GPIO identities stay attached to their physical
connectors. AUTO remains disabled and its calibration was not changed.
Full 255/255 wheel effort and all existing stop/reversal protections remain.

The real-sketch host tests passed with the new orientation, checking forward,
reverse, pivot, combined steering, radio throttle, timeout and disarm. Native
USB firmware compiled (332,783 bytes flash, 21,960 bytes static RAM), uploaded
and passed flashed-data hash verification. Five CRC-valid telemetry packets
with increasing uptime confirmed boot; latest status was `mode=0`, `fault=2`.
No physical movement command was sent during validation.

## A/D steering polarity corrected — 24 October 2026

At the user's request, STEERING_SIGN=-1 now reverses yaw for USB keyboard and
radio MANUAL. The previous MANUAL_FORWARD_SIGN=-1 translation correction and
255/255 wheel effort remain. Keyboard yaw is reversed by swapping the side
commands before applying the existing forward orientation. No GPIO wiring
assignments or implement settings changed.

The real-sketch host checks passed, including A/D pivots, W+A/W+D combined
commands, matching radio steering, W/S full-power directions and stopping.
The native USB build compiled (332,783 bytes flash, 21,960 bytes static RAM),
uploaded and passed flashed-data hash verification. Five CRC-valid telemetry
packets with increasing uptime confirmed boot; latest status was `mode=0`, `fault=2`.
No physical drive commands were sent during verification.

## USB excavator controls added and uploaded — 24 October 2026

The user confirmed MD10C boom wiring: GPIO42 DIR, GPIO3 PWM/enable. Bucket
uses a single L298N bridge on GPIO47/38 IN1/IN2, with ENA enabled according
to the wiring guide. EXCAVATION_ENABLED=true is now configured. Existing
W/S and A/D direction corrections and 255/255 wheel effort remain.

Keyboard I/K commands boom and J/L bucket. Excavator arming is separate
from wheel arming (button or R), requires neutral input and a firmware
acknowledgement, and defaults to boom offset 32 and bucket PWM 70. Limits
remain boom offset 48 and bucket PWM 100. Both implements stop on release,
all-stop, focus/input/USB loss, reset or mode exit. Two-second run limits
latch until neutral, with 120 ms reversal pauses and bounded effort ramps.
Telemetry now adds enabled/armed flags and the two-bit run-limit mask while
retaining compatibility with legacy wheel-only packets. A legacy K command
disarms both implements, so existing zero/close paths inhibit them.

- All 56 automated tests passed; two optional OpenCV tests skipped. New
  tests cover neutral arming and acknowledgement, held/opposite/released
  implement keys, simultaneous wheel/implement commands, ownership, missing
  capability, arming/input timeout, feedback decoding, command bounds and
  real pseudoterminal transport. Real-sketch host tests additionally check
  GPIO3 inhibit, both bucket directions, eight-channel PWM allocation,
  two-second latching, neutral reset, reversal, legacy-command disarm and
  firmware command loss.
- Native USB firmware compiled: 333,795 bytes flash and 22,000 bytes static
  RAM. Upload passed esptool hash verification. Actual boot telemetry
  reported STOP/fault 2 (no receiver), excavator enabled, disarmed and no
  latched limits, confirming PWM setup succeeded.
- A successful headless Chromium run with fake controller feedback checked
  separate arming, I/K, J/L, both implements together, release of each,
  concurrent driving/boom, and focus-loss stop/disarm of all motors. This
  host also intermittently stalls headless localhost navigation at
  about:blank before page execution; those launches do not test the app.
  The optional browser check now logs its temporary browser network session
  and waits for page navigation before checking application behavior.
- The physical S3 acknowledged keyboard mode and separate excavator arm
  using **only zero-effort commands**, then acknowledged STOP with excavator
  disarmed. No nonzero motor command was sent. Actual raise/lower/curl/dump
  directions, end-limit operation, loads and stopping behavior remain for
  physical commissioning.

The confirmed interface follows the existing wiring guide and the
[Cytron MD10C control modes](https://www.cytron.io/tutorial/controlling-md10c-with-arduino)
and [ST L298 documentation](https://www.st.com/en/motor-drivers/l298.html).
The MD10C's PWM input is driven LOW at stop/reset rather than strapped HIGH.

## Boom shield PWM D9 / DIR D8 — 24 October 2026

The user's shield labels and requested selector positions supersede the earlier
MD10C assumption. Boom shield PWM is selected on D9 and DIR on D8. The ESP32
connections stay GPIO3 -> U4 A8/B8 -> shield D9, GPIO42 -> U4 A5/B5 -> shield D8.
These D-numbers are on the boom shield; ESP32 GPIO9/8 remain reserved encoders.
Physical wiring/jumper changes must be made by the user with motor power off.

Firmware now uses sign-magnitude PWM/DIR for the boom: speed PWM is on GPIO3
and GPIO42 is digital direction. Stop/reset commands zero PWM. LEDC allocation
was moved from GPIO42 to GPIO3, preserving the eight-channel limit and all
existing timeout, run-limit, neutral-arm and reversal behavior. Boom effort is
now PWM duty (default 32/255, limit 48), rather than the old DIR offset around
50 percent. Bucket and wheel control and direction corrections remain intact.

All 56 automated tests passed, with two optional OpenCV skips. Host firmware
checks verify PWM is attached to GPIO3, not GPIO42; both directions use GPIO42
digital levels; stop has zero boom PWM; run limits/reversal and bucket/wheel
behavior still pass. Native USB firmware compiled: 333,791 bytes flash, 22,000
bytes static RAM. Upload passed flashed-data hash verification, and five
CRC-valid telemetry packets with increasing uptime confirmed boot, STOP and
excavator disarmed with PWM setup enabled. No movement commands were sent.

## Full actuator PWM requested and uploaded — 24 October 2026

At the user's explicit request, both BOOM_MAX_PWM and BUCKET_MAX_PWM are now
255. The Python protocol and CLI accept +/-255 and defaults for both actuators
are 255/255 PWM. The old commissioning ceiling assertion was replaced with
the valid 8-bit PWM range; separate arming, two-second run limits, neutral
reset, ramps, reversal pause and stop/watchdog protections are retained.
Wheel settings, direction corrections and boom shield D9/D8 wiring remain.

All 57 automated tests passed (two optional OpenCV skips), including full
255 PWM at both actuator outputs in both directions, neutral stopping,
reversal and command loss. The native USB build compiled (333,771 bytes flash,
22,000 bytes static RAM), uploaded and passed flashed-data hash verification.
Five valid telemetry packets with increasing uptime confirmed STOP and
excavator disarmed with PWM setup ready. No physical movement command was sent.

The existing keyboard controller was stopped cleanly before upload, then
restarted in the background with --boom-effort 255 --bucket-effort 255. Live
HTTP status confirmed both efforts 255, fresh telemetry and all controls
disarmed. The user must refresh the browser page and explicitly re-arm.
Changing PWM does not verify driver power, hardware wiring, actuator direction,
loaded operation, end limits or actual motor movement.

## Boom DIR D12 and bucket PWM diagnostics — 24 October 2026

At the user's request, the boom shield DIR selector/wire now belongs on D12;
PWM remains D9. ESP32 GPIO42 through U4 A5/B5 still supplies direction and
GPIO3 through U4 A8/B8 supplies PWM. This is a physical shield jumper/header
selection, not a change to ESP32 GPIO12. The rear-right shield also uses its
own D9/D12 selection: keep these separate boards' signal wires unjoined.

The user also reported the L298N was not receiving commands. The key/protocol
path and real-sketch host tests pass for J/L in both directions, but driver
input voltage, ENA enable, motor output wiring and supplies remain unverified.
The page now distinguishes requested `bucket_command` from firmware
`bucket_output_pwm`, with equivalent boom feedback. Firmware reads programmed
LEDC duty and reports signed direction; this is not pad-voltage, driver or
motion feedback. Arduino core 3.3.4 represents full-on 8-bit duty as 256,
so readback is normalized to the interface's 255 before signed encoding.

All 60 automated tests passed (two optional camera skips), including legacy
and new telemetry, signed bounds, requested versus applied PWM, USB parsing,
GPIO routing and normalizing full-on peripheral duty. Native USB build used
333,879 bytes flash and 22,000 bytes static RAM. Upload passed esptool hash
verification. The physical board acknowledged neutral keyboard/excavator
arming with zero readback and then STOP/disarm. No movement commands were sent.
The controller was restarted with both actuator efforts at 255, fresh USB
telemetry, PWM readbacks zero, and everything disarmed. Actual L298N wiring
and movement cannot be confirmed without the user's hardware observations.

## Bucket movement confirmed; sustained speed limited at full PWM — 24 October 2026

The user confirmed the bucket ENA jumper is fitted and the motor is on
OUT1/OUT2. During a live L press, the running controller reported excavator
ready, bucket_command=-255, bucket_output_pwm=-255, no fault and fresh USB
telemetry. The user subsequently confirmed bucket movement but reported slow
speed throughout the hold, not only the initial ramp. Current firmware limits,
CLI defaults and the running app all specify 255/255 actuator PWM.

No further PWM increase is available at this 100 percent duty setting. No
firmware, ramp, voltage or run-limit settings were changed for this diagnosis.
Motor rated voltage, driver supply voltage and loaded motor-terminal voltage
are needed to assess the supply, L298 voltage drop, load and motor/gearing.
See the [ST L298 datasheet](https://www.st.com/resource/en/datasheet/l298.pdf),
electrical characteristics, for bridge saturation/drop specifications.

## LiDAR-only navigation — 25 October 2026

Added `autonomous_drive.py` and `lidar_navigation.py`. Localization uses the
existing point-to-line scan matcher on consecutive LiDAR scans, seeded by
LiDAR-measured velocity. The controller ignores encoder counts, builds a local
occupancy map and follows configured waypoints through the existing USB PWM
interface. Firmware and keyboard controls were not changed. Planning and live
collision checks use a maximum-speed stopping envelope because PWM does not
provide closed-loop speed control.

- Closed-loop `autonomous_drive.py --simulate` reached all three stations in
  65.0 simulated seconds. The scanner had 2 mm point noise and simulated wheels
  had unequal response factors (0.92 left, 0.97 right). Final localization error
  was 0.01817 m; minimum clearance to the circular obstacle surface was
  0.89672 m. Ground truth was used only by the sensor/actuator simulation and
  collision/result checks. This was a raycast test, not Gazebo or hardware.
- Ten new tests cover scan-only pose tracking, duplicate/stale/gapped scans,
  motion jumps, unobservable geometry, monitor/station behavior, live obstacle
  veto, PWM direction/bounds, zero-command arming, receiver stop, mode/epoch
  changes, reset/fault/stale USB rejection, stop-before-close after tracking
  failure, and no motor-port access in monitor mode.
- Full regression suite: 70 tests run, OK, two optional camera tests skipped.
  Python compileall passed. Existing tests execute the actual ESP32 sketch
  against host GPIO/UART fakes, retaining keyboard and excavator regression
  coverage. No new firmware build/upload was needed.
- No ESP32 or LiDAR USB device was present in this environment. Physical
  navigation, scanner orientation/baud, PWM speed bounds, braking and loaded
  operation have not been verified. See `docs/LIDAR_AUTONOMY.md` for setup and
  explicit monitor/arm commands. The implementation provides local mapping;
  it does not provide loop closure or global relocalization.

## Autonomous browser tab — 25 October 2026

The existing keyboard page now includes Keyboard and Autonomous control tabs.
The Autonomous tab connects the LiDAR, displays the occupancy/clearance map,
rover heading, goal and path preview, accepts map clicks or forward/left offsets
from the current tracked pose, and starts/stops a single-destination mission.
Arrival automatically stops/disarms; terminal station confirmation is not used.

`RoverControl` is the sole USB command supervisor. The LiDAR mapper/planner runs
in a separate worker which never writes motor commands. A revision check rejects
results overtaken by stop, map reset or destination changes. Keyboard operation
retains its separate implement arm and does not require LiDAR, NumPy or a Pi
configuration file until mapping is requested.

- Full Python regression suite: **83 tests, OK, two optional camera skips**.
  Python compileall passed.
- New tests cover relative goals at a rotated/nonzero current pose, fixed map
  destinations, unknown/out-of-bounds/clearance rejection, stale map IDs,
  pending map updates, hardware gates, exclusive command ownership, zero
  handshake, browser loss, stale worker output, tracking failure, receiver
  takeover/stop, completion, reset interlocks and missing LiDAR configuration.
- A test runs the actual mapping worker, LiDAR scan matching, grid planner and
  follower to a browser-selected destination in a closed-loop raycast scene.
  Its scanner is synthetic; the navigation worker receives no encoder or
  ground-truth pose. Sensor shutdown is also checked.
- Headless Chromium with fake controller and mapper feedback passed the full
  existing WASD/excavator regression, plus tab switching, relative destination
  selection, map-click coordinate conversion, route preview/start, automatic
  arrival stop and stopping when returning to Keyboard. The browser check is
  `tests/browser_keyboard_check.py`; it opens no physical device.
- No physical serial devices or rover-controller process were available here.
  No hardware was flashed or moved. Start the updated `keyboard_drive.py` on
  the Pi with its physical configuration; see `docs/LIDAR_AUTONOMY.md`.

## Live LiDAR display repair — 25 October 2026

Physical devices became available during diagnosis: the Espressif native USB
controller on `/dev/ttyACM0` and the CP2102 LiDAR adapter on `/dev/ttyUSB0`.
Created the previously missing local `raspberry_pi/config.json` with their
stable by-id paths, retaining `hardware_confirmed=false`. Installed
`rplidar==0.9.2` in `.tools/venv`.

The scanner initially returned a response-body error. Startup now sends STOP
and drains pending input before requesting framed health, with a one-second
startup serial timeout. A direct device check returned device info and
`('Good', 0)` health. The adapter subsequently read 52 scans during an
8-second check, generally 170–174 accepted points with a 122–126 degree
uncovered sector. These scans correctly fail the navigation coverage gate.

The interface previously published no image until full scan usability and ICP
succeeded. It now renders unregistered scan returns as a labelled live scanner
preview while waiting, shows point-count/age/coverage diagnostics above the
canvas and preserves the last occupancy map after tracking failure. None of
these display changes permits autonomous movement with invalid scans.

Startup also respects the configured controller port and keeps the dashboard
available for mapping when the ESP32 cannot be opened. Drive remains disarmed
without fresh controller telemetry.

- All 88 regression tests passed, two optional camera tests skipped.
- Headless Chromium passed the existing keyboard/excavator and autonomy checks
  plus drawing an incomplete scan preview and showing its coverage error.
- Python compileall passed.
- Started the physical dashboard with `.tools/venv/bin/python`. Its authenticated
  LiDAR-connect endpoint returned HTTP 200. Live `/status` showed 170 scan
  points, 0.206 s age, a 124.83-degree gap, WAIT_SCAN and preview coordinates.
  Actual controller telemetry was fresh, STOP, fault 2 (no receiver), disarmed.
  No nonzero wheel/implement commands, firmware changes or uploads were made.

## Frame-occluded scans and tight-space planning — 25 October 2026

At the user's request angular coverage is no longer a navigation gate.
`lidar_max_gap_deg` is retained only for configuration compatibility and is
ignored by scan usability. Freshness, external tracking points, scan-matching
observability and actual collision checks remain in use.

Added chassis self-masking based on the configured rectangular body and scanner
mounting offsets. Frame returns are excluded from localization and obstacle
checks and the chassis is drawn grey. Unobserved space stays grey/unknown.
The local Pi profile enables rectangular footprint planning, 5 cm resolution
and a 3 cm obstacle margin. Other profiles can retain the original circular
planner. The new planner checks heading-dependent chassis occupancy, pivot
sweeps, unknown space and directional reaction/braking travel. A bounded search
keeps a difficult plan from monopolizing the mapping worker.

ICP now trims by surface-normal group to retain corridor end-wall features.
It also accepts a bounded, stable millimetre-scale pose cluster when noisy
nearest-neighbour assignments oscillate. All residual/overlap/observability
and correction-magnitude checks remain. A rejected revolution publishes
TRACKING_HOLD with zero command and cancels an active trip. The mapper can
retry against the last accepted scan while its tracking gap remains valid;
it never invents a pose or automatically re-arms a cancelled trip.

- **99 tests passed, two optional camera skips.** New coverage includes large
  missing sectors without an angular gate, exact chassis masking with scanner
  offsets, preserving close external obstacles, narrow passage planning,
  intermediate corner sweeps, unknown-space checks, front braking clearance,
  moving away from a rear obstacle and recovery after a rejected scan.
- A closed-loop scan-only test navigated a 0.50 m wide chassis through a
  0.62 m wide corridor with a 120-degree rear frame occlusion and unequal wheel
  response. It checks actual chassis clearance at every step and arrival.
- Headless Chromium passed the keyboard/excavator and autonomous UI checks.
  Several earlier isolated launches stalled before page execution at
  about:blank; the final run completed. Python compileall passed.
- Physical scans were accepted and mapped with roughly 148-degree missing
  coverage after frame masking. A monitor-only preview reached a point about
  0.425 m forward with a nine-point planned route. An eight-second physical
  monitoring check published 73 ready updates.
- Restarted the actual web service and connected its mapper. Live status
  confirmed MONITOR, ready=true, coverage_check_enabled=false, a 148.28-degree
  gap, six masked frame returns and 47 drivable centre cells in that scan.
  The ESP32 remained STOP/disarmed. Physical dimensions and PWM-speed settings
  retain their existing confirmation flag; no nonzero drive or implement
  commands were sent, and physical autonomous travel was not tested.

## User-confirmed hardware enabled and firmware uploaded — 25 October 2026

The user explicitly confirmed that the hardware has been fully validated and
requested enabling hardware confirmation and uploading the controller.
`raspberry_pi/config.json` now has `hardware_confirmed=true`.
`HardwareConfig.h` already had `HARDWARE_CONFIRMED=true`; the firmware profile
retains its working keyboard/excavator settings and encoder-disabled profile.
LiDAR-only web navigation uses USB PWM mode, so enabling encoder firmware AUTO
or claiming encoder calibration is unnecessary.

- All **99 regression tests passed**, with two optional camera skips.
- Built using the installed Arduino ESP32 core **3.3.4**, ESP32S3 Dev Module,
  16 MB flash, OPI PSRAM, hardware USB CDC/JTAG and CDC On Boot. Build size:
  **333,879 bytes flash / 22,000 bytes static RAM**.
- Uploaded bootloader, partition table, boot_app0 and application to the
  connected ESP32-S3 revision v0.2, MAC a0:f2:62:e2:e9:34. All esptool 5.1.0
  flashed-data hash checks passed; the controller reset successfully.
- Five CRC-valid boot telemetry packets had advancing uptime. Latest checked
  boot state was STOP/fault 2 (no receiver), implements enabled but disarmed,
  boom and bucket PWM readbacks zero.
- A physical **zero-command-only** USB mode handshake was acknowledged in
  KEYBOARD/PWM mode, then STOP was acknowledged. No nonzero wheel or implement
  commands were sent during this validation.
- Restarted the combined dashboard using `.tools/venv/bin/python` on port 8080.
  Its actual authenticated mapping and goal endpoints accepted a preview-only
  destination about 0.425 m forward, with `hardware_confirmed=true`, a valid
  nine-point route, 162 tracking points and no angular coverage gate.
- Cleared the diagnostic destination by resetting the map while stopped.
  Final live status: hardware-confirmed, map ready, controller STOP, keyboard
  disarmed, autonomy inactive and no destination selected. The user starts an
  actual trip by selecting a destination and pressing Start in Autonomous.

The user's hardware-validation statement is the basis for enabling the Pi
confirmation flag. This upload/readiness check verified boot, neutral arming,
telemetry, mapping and route preview; it did not execute physical autonomous
travel or operate the implements.

## LiDAR freshness and processing-delay repair — 25 October 2026

Diagnosed the reported stale-data stops against the running physical dashboard.
Before repair, 50 status samples at 10 Hz all reported MONITOR but trusted scan
age was 0.240 s minimum, 0.350 s median, 0.432 s at the 95th percentile and
0.489 s maximum. The configured 0.350 s cutoff was being exceeded during
otherwise valid mapping. The worker repeatedly planned the same scan/goal,
and the browser repeatedly transferred and redrew the full 240x240 map.

Changes:

- Process each scan/revision once. A new command can reuse one still-fresh scan;
  duplicate polling never advances its measurement or result timestamp.
- Build display arrays at 5 Hz, version map transfers, render the occupancy
  image as cached pixels and encode status outside the publication lock.
  Control uses the live grid independently of the cached display.
- Remove the separate 250 ms result and 200 ms processing cutoffs. The actual
  measurement must be within its configured budget when a command is used;
  republishing cannot make an expired measurement fresh.
- For the measured Pi/scanner profile, use a 450 ms scan budget together with
  an 850 ms reaction/stopping allowance. Configuration validation requires
  scan age plus the 300 ms firmware watchdog to fit inside reaction time.
  The firmware watchdog itself was not changed.
- A transient late/rejected update sends zero wheel commands while validating
  USB mode/epoch and browser ownership. The existing trip can resume only on
  a fresh registered result within a 600 ms bounded hold. STOP, takeover,
  serial/controller failure, hard fault or persistent loss cancels it; none
  automatically re-arms. Scan-reference gaps can span 600 ms while incoming
  measurements still must be fresh and pass registration/motion checks.
- Expose processing/result/trusted-scan ages and hold reasons in status.
  The browser labels a short hold as waiting for LiDAR with the rover stopped.

Validation:

- Full unittest suite: **109 tests run successfully, two optional camera skips**.
  New cases cover duplicate-scan work/timestamps, safe 200+ ms processing,
  measurements expiring during processing, skipped revolutions, cached map
  transfer/invalidation, linked timing/braking budgets, zero output during
  recovery, fresh-only resumption, hold timeout, STOP and receiver takeover.
- Python compileall and V8 compilation of the browser script passed.
  Optional Chromium automation stalled before page execution at about:blank
  during this change, as previously observed on this host; it did not verify
  the updated page. HTTP cache/transport tests and actual live endpoints passed.
- A first optimized live check reduced median trusted scan age to 0.284 s and
  95th-percentile age to 0.368 s with typical processing around 0.041 s.
- Final stationary physical check used a valid route preview and 200 status
  samples over about 20 seconds. **Zero expired samples** occurred under the
  0.450 s budget. All samples were MONITOR; the route remained reachable.
  Trusted scan age: median **0.2757 s**, p95 **0.3492 s**, max **0.3707 s**.
  Processing: median **0.0347 s**, p95 **0.0579 s**, max **0.0800 s**.
  Result age: median **0.0905 s**, p95 **0.1612 s**, max **0.2009 s**.
  Median version-aware status payload was approximately **10,004 bytes**;
  an unchanged full status response was approximately **354,796 bytes**.
- Cleared the diagnostic destination and left the service running with
  hardware_confirmed=true, map ready, no active trip, controller STOP and
  all controls disarmed. No nonzero physical drive/implement commands were
  used in these checks; autonomous travel under load was not exercised.

## 30 percent faster autonomous cruise and smoother turning — 25 October 2026

At the user's request the physical Pi profile now has `cruise_mps=0.156`,
previously 0.120. Autonomous maximum effort remains 64/255, the wheel-speed
bound remains 0.25 m/s and maximum requested yaw remains 0.50 rad/s. Hardware
confirmation remains true.

Added `SmoothFollower` with arc pursuit, a longer lookahead, heading-noise
suppression, separate pivot entry/exit angles, bounded velocity/yaw changes
and steering smoothing. Corners are retained instead of being skipped by the
lookahead. Collision-checked pivots avoid repeatedly resetting a forward arc
when rotation is needed first. All resulting commands are collision checked;
arrival, holds, obstacles and no-path conditions still stop immediately.

Testing exposed two additional sources of stop/start motion. Grid-centre
quantization and one nearest start heading could reject feasible continuous
paths during slow alignment; the planner now prefers swept-checked straight
segments and checks adjacent seed headings. Repeated per-node footprint-array
queries were also expensive; heading/turn clearance maps now use vectorized
caches over a nearby region, widening within the planning budget. Checked
reachable prefixes retain terminal mission progress toward not-yet-observed
goal footprints.

The old rectangle rollout scaled every nonzero command to full wheel speed,
so slowing near a corner did not reduce the stopping envelope. It now uses the
commissioned effort/speed scale with a configurable 1.3 reserve, half a PWM
count of quantization and the absolute wheel cap, plus continued measured
translation **and yaw**. This relies on the configured PWM/speed calibration;
user hardware confirmation remains the basis for that configuration.

Validation:

- **121 tests run successfully; two optional camera tests skipped.** New cases
  check the 30 percent steady cruise target, 40/255 straight-cruise effort,
  continuous steering across the old pivot threshold, acceleration/yaw limits,
  heading noise, pivot hysteresis, restart from zero, immediate safety/arrival
  stops, checked pivot fallback, corner retention, vectorized clearance
  equivalence, unknown-space prefixes and measured coasting/pivot envelopes.
- Python compileall passed.
- A closed-loop simulation using the actual updated Pi profile, 2 mm scan noise,
  unequal wheel response and no encoder/ground-truth input to navigation reached
  all three stations in **51.8 simulated seconds**. Final position error was
  **0.00757 m**. Minimum obstacle-surface distance from the simulated rover
  centre was **0.39086 m**; the test also rejected chassis collisions.
- The narrow 0.62 m corridor / 0.50 m chassis / 120-degree frame-occlusion test
  still reached its destination and checked physical chassis clearance.
- During physical checks the CP2102 LiDAR adapter disappeared entirely from
  `/dev/serial/by-id/` and `/dev/ttyUSB0`. The prior mapper had reported a serial
  disconnect. The user was asked to reconnect USB/power. No live moving test
  of the new speed/turn settings was possible with that device absent.
- Restarted the combined dashboard with the updated source/configuration and
  controller stopped/disarmed. No nonzero physical drive or implement commands
  were sent. The ESP32 firmware did not require a change for these Pi settings.

## Open-ground waypoint initialization — 25 October 2026

Removed the coupling between destination entry and nearby mapped obstacles.
The worker now publishes a grey coordinate canvas and map identity before the
first usable scan. Map-coordinate destinations can be saved in unknown cells;
relative destinations can use a fresh tracked pose or the stationary starting
origin before localization. Pending goals persist until positioning/route data
arrive. Known occupied target cells, map bounds, old map IDs and input ordering
remain validated. Untracked commanded motion invalidates the origin and
requires an explicit stopped reset.

The RPLIDAR adapter now assembles revolutions from `iter_measures`. The previous
`iter_scans` API dropped empty revolutions, so a healthy scanner facing open
ground could appear to supply no scan data. Empty frames now retain acquisition
time and report zero accepted hits; they never certify unknown space as free.
The physical profile now pre-screens at 60 tracking points. Initial scan-matching
ambiguity waits/retries for positioning features instead of latching a permanent
fault. Pose quality and observability checks remain in force.

Browser navigation can use a checked, observed partial route toward the saved
point and replan as observations grow. A grey destination does not itself
certify the intervening space. Fully featureless ground still cannot produce a
LiDAR-only moving pose; the interface reports positioning pending rather than
inventing motion from wheel commands. A hard-fault reconnect while stopped
creates a new map/origin and clears the old goal.

- **130 tests run successfully; two optional camera skips.** New cases cover
  empty-scene goal entry, origin-relative goals before localization, editing a
  pending goal, unknown goal cells, motion invalidating the initial reference,
  occupied/out-of-bounds/stale-map rejection, waiting through empty/degenerate
  scans, preserving a goal as landmarks arrive, canvas preservation on driver
  failure, hard-fault reconnect and empty raw revolutions.
- Python compileall and V8 compilation of the updated browser script passed.
  Optional Chromium automation again stalled before application execution at
  about:blank; that attempt did not validate the new UI.
- Restarted the actual dashboard. Its authenticated endpoints accepted a
  **2.0 m forward relative destination with zero observed cells** in the
  57,600-cell planning map, ready=false and no localization. Status showed
  selected_goal=[2,0], goal_status=WAIT_LOCALIZATION, controller STOP and
  autonomy inactive. No nonzero movement commands were issued.
- Cleared the diagnostic target. The CP2102 LiDAR adapter remains absent from
  the physical USB namespace, so an actual open-ground moving test was not
  possible. ESP32 telemetry remains available. Existing 0.156 m/s cruise and
  smooth-turn settings are preserved.

## Installed RPLIDAR API correction — 25 October 2026

The reported `RPLidar has no attribute iter_measures` error was caused by an
incorrect adapter method name. Inspection of the installed `rplidar==0.9.2`
source confirmed that its raw-measurement API is spelled `iter_measurments`.
The adapter now uses that actual method while retaining empty-revolution
publication and acquisition timestamps. The preceding record's reference to
`iter_measures` describes the incorrect call and is superseded here.

The existing unconstrained mocks had accepted the nonexistent attribute.
Driver mocks now use the installed RPLidar class as their specification when
available, with a strict pinned-API specification for environments without the
optional driver. A misspelled raw-measurement method now fails the tests.

- Full suite run in the actual installed-driver venv: **130 tests successful,
  two optional camera skips**. Empty-revolution and startup/flush checks passed
  against the real driver's API specification. Python compileall passed.
- The CP2102 LiDAR adapter is connected again. A physical read check received
  **23 complete revolutions in four seconds**, with 165–166 external points
  and approximately 0.163–0.176 s age in the first three observed samples.
- Restarted the dashboard and connected its physical mapper. The actual HTTP
  endpoint returned MONITOR, ready=true, 166 points, approximately 0.227 s scan
  age, hardware_confirmed=true and cruise_mps=0.156. Controller remained STOP,
  keyboard disarmed and autonomy inactive. No nonzero motor commands were sent.

## Route waiting separated from tracking recovery — 25 October 2026

The reported route recovery timeout with a 0.28-second-old trusted scan came
from treating `WAIT_ROUTE` as localization not ready. Healthy localized route
misses now remain ready and command zero speed under a separate 10-second route
wait/replan timer. Actual expired scans retain the short tracking recovery
timeout. Route timeout retains the selected destination and reports the planner
reason. STOP, receiver takeover and USB watchdog handling remain in force.

Starting with the same destination preserves the preview route. A planner miss
may reuse its remaining portion only after rechecking the latest map, chassis
clearance and corner sweeps. Unknown space, new occupied cells or a changed
destination invalidate reuse.

- **138 tests passed, with two optional camera skips.** Eight new tests cover
  route waits, fresh-route resumption, route timeout and retained goals, genuine
  scan expiry, operator STOP, checked cached routes and worker readiness.
- Python compileall and V8 compilation of the dashboard script passed.
- Restarted the actual dashboard and connected the physical LiDAR. MONITOR
  returned ready=true, localized=true, 164 points and scan age about 0.263 s.
  A 0.4 m relative preview was accepted but reported
  `CURRENT_FOOTPRINT_NOT_CLEAR`. A subsequent grid check found occupied cells
  near the front-left clearance boundary (body-relative centres about
  [0.269,0.279] and [0.319,0.280] m), with no unknown cells under the chassis.
  These cells were not masked or overridden. The timing fix does not establish
  that this particular physical route is clear.
- Cleared the diagnostic destination and reset the stopped map. Final status
  was STOP/disarmed, wheel PWM [0,0], no destination, ready=true and scan age
  about 0.235 s. No nonzero physical motor commands were issued.


## 29 October 2026 — two-actuator bucket on SHIELD-MDD10

User confirmed two separate bucket linear actuators, one on each channel,
and requested half speed on one side. Replaced the L298N IN1/IN2 waveform
with sign-magnitude PWM/DIR. GPIO47 is channel 1 PWM; GPIO38 is shared DIR.
GPIO4 is now channel 2 PWM and must be disconnected from the old FL encoder
signal. A compile-time guard prevents enabling encoders with this assignment.

Channel 2 defaults to 50% of channel 1's applied duty in both directions
(`BUCKET2_PWM_PERCENT=50`). At full command the duties are 255 and 128.
The second PWM uses the S3 MCPWM peripheral at 1 kHz, because all eight LEDC
channels are used. The existing telemetry reports channel 1 duty only.
Both channels retain immediate stop, neutral arming, ramp, reversal pause,
radio run cap and USB watchdog. A runtime MCPWM write error inhibits outputs.

- ESP32-S3 N16R8 compilation passed: 344,483 bytes program, 22,032 bytes static RAM.
- Full suite: 155 tests run successfully, including two optional skips.
- Expanded real-sketch host checks passed for disabled hardware, disabled
  excavation, 50% second-channel duty, and 100% second-channel duty. Checks
  cover both directions, intermediate and endpoint duties, direction changes
  only at zero duty on both channels, release/disarm/watchdog stop, and an
  injected MCPWM write failure. Python compileall passed.
- Updated current wiring/startup docs and README. Selector pins were checked
  against the Cytron-authored SHIELD-MDD10 Rev 1.0 layout: PWM1 D3, DIR1 D4,
  PWM2 D6, DIR2 D7. The two direction inputs share buffered GPIO38.
- No USB serial device was visible under /dev/ttyACM*, /dev/ttyUSB* or
  /dev/serial/by-id in this environment. Build artifacts are prepared in
  build/esp32s3; this revision has **not been uploaded or physically tested**.
- Half PWM duty is not a measured half RPM or position synchronization.
  Put the faster actuator on channel 2, test unloaded and tune the percentage
  to measured travel. No physical motion commands were sent.


## 29 October 2026 — bucket PWM2 moved to free GPIO48

At the user's request, moved BUCKET2_PWM from GPIO4 to GPIO48, previously
unused by rover signals. Restored GPIO4 in the full encoder pin reservation
and removed the encoder-disable assertion that was needed for the GPIO4
assignment. GPIO48 is now included in uniqueness and S3 output-pin checks.
The 50% second-channel duty setting, direction and keyboard controls are unchanged.

Updated current wiring and startup docs: GPIO48 -> bucket shield PWM2/D6,
with 10 kOhm pulldown. GPIO4 remains FL encoder A. Some carrier revisions
connect RGB LED DIN to GPIO48; no RGB/NeoPixel code may claim this pin.

Firmware compilation passed (344,483 program bytes, 22,032 static RAM bytes).
The real-sketch host test passed all four hardware/auxiliary/ratio profiles;
all six ESP32/Gazebo pin-map and related tests passed. Tests explicitly check
MCPWM uses GPIO48 and every encoder signal remains reserved without overlap.
No USB serial controller is detected, so this revision is built but not uploaded.
No physical motion commands were sent.


## 29 October 2026 — GPIO48 firmware uploaded

USB device A0:F2:62:E2:E9:34 reappeared on /dev/ttyACM0. Stopped the
cat-rover user service, uploaded the prepared GPIO48/50% channel-2 image
with arduino-cli, and restarted the same service. Esptool identified the
ESP32-S3 rev 0.2 and verified hashes for all flashed regions. The controller
returned fresh telemetry, ready=true, fault=0, implements_ready=true, no
held keys, wheel commands [0,0], and boom/bucket requests and PWM readback 0.
The existing persistent armed readiness service configuration was retained.
No nonzero physical motion commands were issued; actuator balance and the
GPIO48 signal at the shield still require a physical operating check.


## 29 October 2026 — bucket no-response live diagnosis

User reports neither actuator moves and no MA/MB indicator lights, while
power LED is on and ERR/OC indicators are off. Initial observation caught
only idle input. A subsequent read-only observation captured L request -255
with firmware bucket PWM readback ramping to -255, and J request +255 with
readback ramping to +255; releases returned readback to zero. Telemetry stayed
fresh, implements ready/armed and fault=0. No commands were sent by diagnostics.

The later samples establish browser/USB command reception and channel-1 PWM
peripheral programming during the user's key presses. They do not measure
GPIO voltage, channel-2 waveform or driver input voltage. No speculative
firmware changes or reflashing were performed. Next checks are physical
selector positions (PWM1 D3, DIR1 D4, PWM2 D6, DIR2 D7), input continuity,
common ground and driver input voltages. Observation is recorded in
/tmp/rover-mdd10-input-check.jsonl.


## 29 October 2026 — alternate bucket channel 2 shield headers

At the user's request, changed the documented channel 2 shield selections
from PWM2 D6 / DIR2 D7 to PWM2 D10 / DIR2 D12. Confirmed both alternatives
in the Cytron-authored SHIELD-MDD10 Rev 1.0 board-layout image. The ESP32
outputs remain GPIO48 PWM2 and shared GPIO38 DIR; firmware need not change
or be reflashed for shield header/jumper selection. The user must move both
wires and the Motor 2 selector jumpers with motor power off. Restore GPIO47
to channel 1 D3 following the earlier diagnostic signal swap. No physical
wiring or motor operation was verified, and the no-response fault is still
unresolved. Updated README and current wiring/troubleshooting guides.


## 29 October 2026 — both bucket channels at full duty

User requested 100% speed for both bucket motors. Changed
BUCKET2_PWM_PERCENT from 50 to 100; both directions now permit 255/255 duty
on both channels. Kept GPIO47/PWM1, GPIO48/PWM2, shared GPIO38/DIR and the
current shield channel-2 D10/D12 selector instructions. Updated current docs
and the default configuration test; firmware harness still tests both 50%
and 100% profiles, including MCPWM full-high and zero endpoints.

Build passed (344,479 program bytes, 22,032 static RAM bytes). Real-sketch
host test and all six ESP32/Gazebo checks passed. Uploaded to S3 MAC
A0:F2:62:E2:E9:34 via native USB; all flashed-region hashes verified.
Restarted cat-rover.service; fresh telemetry reported ready=true, fault=0,
implements_ready=true and all command outputs zero. No nonzero physical
commands were sent. This sets duty limits and does not establish measured
motor speed or resolve the previously reported channel-2 hardware fault.


## 21 November 2026 — split wheel/excavator classic ESP32 system

Added wheel_controller (role 1) and excavator_controller (role 2), sharing
esp32/dual_controller/Controller.h and DualConfig.h. Targets are classic
ESP32-WROOM-32 DevKits without PSRAM on GPIO16/17, ESP32 Arduino core 3.3.4,
4 MB flash/default partitions. The existing S3 firmware is retained separately.
The wheel board owns ten output signals (each BTS7960 has one shared enable)
and eight reserved encoder inputs. The excavator owns six independent PWM/DIR
signals. Both accept buffered iBUS on GPIO23 and USB-UART on GPIO1/3.

Wheel/boom/bucket full PWM and the existing manual orientation corrections
are retained. Encoders stay disabled pending measured calibration; AUTO stays
locked. Classic ESP32 uses six LEDC wheel channels or three excavator channels;
no S3-only GPIOs or MCPWM code are included in the new targets. Role-specific
stop/setup functions do not touch the other role's aliased pin constants.
Fixed auxiliary run timers carrying over a stopped USB session into a new
radio session. Bucket 2 has independent direction and polarity correction.

Telemetry carries an explicit controller role. DualSerialLink validates roles,
uses each board's own clock/epoch/sequence, merges wheel feedback with excavator
status, and refuses mixed legacy/dual firmware or swapped USB ports. It attempts
neutral/STOP on both boards when either USB board fails or restarts during
keyboard operation; each firmware retains its independent 300 ms watchdog.
Intentional STOP accepts the ordinary receiver-absent fault and can rearm.
Physical radio MANUAL remains under the operator's receiver failsafe.

Updated keyboard, LiDAR autonomous, checkpoint and main hardware entry points
to use controller_layout and excavator_port. Single-board operation and Gazebo
remain supported. Added dual config example, build/upload scripts, updated
service template and Windows chip selection, and a complete dual wiring guide.
Default build script now builds dual; legacy S3 requires the legacy-s3 argument.
Actual config.json and installed user service are preserved because no new USB
ports were identified. The new service template uses explicit browser arming.

Verification:

- Extracted classic ESP32 SDK from the cached official 3.3.4 archive after
  verifying its SHA-256 against the installed Espressif package index.
- Both real Arduino builds passed: wheel 297,487 program bytes / 21,568 static
  RAM bytes; excavator 297,227 / 21,552. Artifacts are in build/wheel and
  build/excavator. No physical flash operation was attempted.
- Full suite: 175 tests run successfully, including two optional camera skips.
  Subsequent targeted dual-link checks: all 19 tests passed.
- Real-sketch host tests cover both roles, wheel encoders enabled/disabled,
  both bucket-2 polarities, pin ownership, wrong-role field rejection,
  neutral arming, PWM endpoints, reversal pause, radio takeover and watchdogs.
- Two real pseudoterminals verify the serial reader, role-tagged telemetry
  parser and encoded command separation with independent epochs/timestamps.
  Additional tests cover swapped/legacy roles, stale packets, either-board
  loss, auxiliary reboot, partial writes, mode acknowledgement, full keyboard
  handshake, requested STOP/rearm, duplicate ports and open-failure cleanup.
- Python compileall and shell syntax checks passed. No browser HTML event
  logic changed, and no nonzero physical motion commands were issued.

Limitations: two replacement boards are not visible in /dev/serial/by-id in
this environment. Board identity, wiring, encoder calibration, actual waveform,
motor direction and actuator alignment require physical commissioning. Both
bucket outputs at 100% do not synchronize actuator position. Configure actual
wheel/excavator USB paths before selecting the dual layout on the live service.


## 22 November 2026 — wheel board uploaded alone

At the user's request, uploaded only wheel_controller to the single connected
CP2102 device /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
(/dev/ttyUSB0). ROM identification confirmed ESP32-D0WD-V3 rev 3.1,
MAC 44:1d:64:f6:6f:e0, 4 MB flash. Initial automatic chip detection stopped
responding; explicit ESP32 ROM flash identification succeeded before uploading.

Wheel build passed: 297,487 program bytes / 21,568 static RAM bytes. Upload
completed and flashed data hashes verified. Read-only telemetry after reset
confirmed controller_role=1, mode=STOP, implements_enabled=false, counts all
zero and fault=2 (receiver/arm unavailable), with no setup fault. No nonzero
motion command or arm command was sent. Excavator board was not flashed.

Stopped the existing cat-rover user service before programming and left it
stopped: it still points at the retired single-S3 configuration, and only one
of the two new controllers is connected. The second USB port and dual runtime
configuration remain to be identified before enabling paired operation.


## 22 November 2026 — wheel-only keyboard arming repaired

Found the installed service repeatedly failing its retired S3 USB-path check,
with no HTTP dashboard running. Backed it up to
~/.config/systemd/user/cat-rover.service.before-wheel-test, created local
config.wheel-test.json (single controller, actual CP2102 wheel port, navigation
hardware_confirmed=false), and changed the installed service to explicit
keyboard arming at wheel effort 64. The dual service template is unchanged.

A neutral HTTP arming check then reproduced a firmware error: repeated R3
requests incremented the board epoch by two, returning immediately to STOP.
loop() captured now before pollUSB(), but R3 parsing updated lastCommand using
a later millis(). Unsigned now-lastCommand underflowed across the millisecond
boundary and falsely triggered the 300 ms watchdog. Moved the loop timestamp
sampling after input processing in the shared dual controller firmware.

Added a regression to the real-sketch host harness: UART command reception
advances simulated millis at the final newline, and enter() executes the real
loop. All four role/encoder/polarity profiles failed before the correction
and passed afterward. Full suite passed: 175 tests, two optional skips.
Both classic Arduino firmware builds passed. Uploaded only the wheel board;
flash hashes verified. The excavator artifact includes the fix for later upload.

On the actual dashboard API, sent only neutral arming/heartbeat frames:
keyboard ready stayed true with fault=0 for over 0.6 s and every motor command
zero. STOP returned to DISARMED/STOP. Service remains running at 64/255 effort,
manual arming, fresh telemetry, final all-zero commands. No nonzero physical
motor commands were sent. Browser refresh is required after service restart.
