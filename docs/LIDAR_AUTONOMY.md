# LiDAR-only autonomous navigation

`raspberry_pi/autonomous_drive.py` localizes from consecutive LiDAR scans,
accumulates an occupancy map, plans A* paths through observed free space and
follows the configured waypoints. Neither wheel encoder counts nor camera
frames participate in this path. It uses the existing firmware's USB PWM wheel
interface (telemetry calls this mode KEYBOARD). The firmware encoder AUTO mode
can remain disabled; the current firmware needs no changes or upload.

`keyboard_drive.py`, `main.py`, the checkpoint dashboard and Gazebo retain their
existing behavior. Only one application can own each serial port at a time.
Stop the keyboard controller before armed navigation. The keyboard web page now includes an Autonomous tab for single-destination
navigation. The terminal runner remains available for configured waypoint missions.

## Configure on the Pi

From the project root:

```bash
python3 -m pip install -r raspberry_pi/requirements.txt
cp raspberry_pi/config.example.json raspberry_pi/config.json
ls -l /dev/serial/by-id/
```

Edit `raspberry_pi/config.json`:

- Set `controller_port` and `lidar_port` to the two distinct USB by-id paths.
  This adapter supports the existing RPLIDAR standard-scan interface; set
  `lidar_baud` to the baud rate of your scanner.
  Verify both links resolve to different devices (`readlink -f`); mapping now
  refuses to open the scanner when its path aliases either ESP32 port.
- Verify `lidar_angle_sign`, `lidar_yaw_deg` and scanner mounting offsets.
  The robot frame is **+X toward the working keyboard W direction**, +Y left,
  positive yaw counterclockwise. If the scanner is still aligned with the old
  front, its yaw offset must reflect the 180-degree front reversal.
- Measure `body_length_m`, `body_width_m` (including any protruding implements),
  `track_width_m` and clearance `margin_m`. Keep implements stationary during
  navigation. They are disarmed by every navigation wheel command.
- Set `waypoints` in metres relative to the rover's starting position and
  heading. Provide a matching `waypoint_names` list. Default stations are
  (2,0), (2,2), (0,2). Each run starts a new map at (0,0,0).
- `lidar_drive_max_pwm` defaults to **64/255**. `max_wheel_mps` must be a
  conservative measured upper bound on wheel speed at that effort, including
  full battery and load variation. `cruise_mps` scales the requested effort;
  this is open-loop PWM, not measured wheel-speed control. Verify turning and
  stopping behavior at this effort and configure `braking_mps2` conservatively.
  The rectangular controller uses that commissioned effort/speed scale, a
  speed reserve and LiDAR-measured motion for stopping clearance. Raising PWM
  requires remeasuring the bound.
- Keep `camera: "none"` and `require_red_at_goal: false`. Encoder diameter/count
  fields remain in the shared configuration but are unused by this runner.
- Leave `hardware_confirmed: false` until these physical settings are verified.

## Navigate from the web interface

After setting the physical configuration above, stop any existing keyboard or
navigation process and start the combined web controller:

```bash
python3 raspberry_pi/keyboard_drive.py --config raspberry_pi/config.json
```

Use `--device /dev/serial/by-id/YOUR_ESP32` if automatic ESP32 selection needs an
override. The keyboard and autonomous tabs share that USB device; do not start
`autonomous_drive.py` or the checkpoint dashboard alongside this process.
Open **http://127.0.0.1:8080** and select **Autonomous**.

1. Click **Connect LiDAR / map**. This opens the configured LiDAR port and
   starts scan-based localization. A grey planning canvas exists immediately,
   including while waiting for returns or a positioning fix. Point count, scan age,
   uncovered angle and port are displayed above the canvas. A tracking fault
   preserves the last map with movement disabled. Keyboard control can still operate without
   a connected LiDAR or a configuration file.
2. Keep the rover stopped while selecting the destination. Click a point
   on the map, including grey/unobserved space, or enter **Forward (m)** and **Left (m)** and click
   **Set relative destination**. Negative values mean backward/right.
   Relative coordinates use the current tracked position and heading when
   available. Before the first positioning fix, they use the stopped starting
   origin. Keep the rover physically still until tracking starts; if it moves
   beforehand, reset the origin before using relative coordinates.
3. The blue cross marks the destination and the green line previews the safe
   route. The destination stays fixed in the map as the rover moves. Grey goals
   are saved while positioning or a route is unavailable. Targets inside mapped
   obstacle cells, outside the displayed bounds or on an old map are rejected.
4. Click **Start autonomous navigation**. With fresh scans, valid localization,
   an observed safe route toward the destination and `hardware_confirmed: true`,
   the rover arms, navigates to
   that single point and stops/disarms automatically within
   `goal_tolerance_m` (default 0.18 m). No terminal station confirmation or
   keyboard movement input is required. Web destinations replace the configured
   waypoint list only for this browser mission; the configuration file is not
   rewritten.
5. Use **Stop ALL / disarm** to cancel. Choose another destination after the
   controller reports STOP, then start again. Switching between the Keyboard
   and Autonomous control tabs also stops all motors before control transfer.

Keep the browser page open and focused during navigation. Window blur, hiding
or closing the browser tab, Space/Escape, stale browser input, a missing status
heartbeat, persistent lost localization, receiver STOP/disarm, mode changes or
controller reset terminate the trip. A second browser cannot take over an active trip;
any browser can issue STOP. No fault automatically re-arms motion.

**New map at current position** discards the local map and anchors a new origin
at the current position/heading. It requires fresh STOP telemetry for at least
one second. Select a new destination after resetting. If manual driving exceeds
the configured LiDAR tracking speed or loses scan overlap, stop and reset the
map before navigating. After fixing a failed/disconnected LiDAR, use
**Reconnect LiDAR / map** while stopped for one second. This starts a new origin
and clears the previous destination; select it again.

The browser displays live map/pose/route data. Map-file export remains available
through the terminal runner below; the browser mapper maintains an in-memory
map for its current process.

## Verify mapping, then drive from the terminal

### Assign an ordered mission

Copy `raspberry_pi/mission.example.json` and edit the stops in order. Coordinates
are metres from the starting pose, with positive `x` forward and positive `y`
left. Use `waypoint` for a transit stop and pair each `pickup` with a subsequent
`drop`. The mission runner stops at pickup and drop and waits for explicit
operator confirmation before continuing. The station labels carry no physical
actuator commands. Simulation reports the station stops and simulates their
confirmation after a stationary delay.

Use `--mission PATH` with the terminal runner below. Keep each stop in a
traversable area with clearance for the entire rover and bucket. The terminal
runner and browser service must have separate runs because they use the same
serial ports.

First test without hardware:

```bash
python3 raspberry_pi/autonomous_drive.py --simulate --maps /tmp/lidar-simulation
```

This runs three waypoints in a raycast room with an obstacle, 2 mm point noise
and unequal wheel response. Ground truth only drives the simulated sensor and
checks the result; it is never supplied to navigation. This is an algorithm
check, not a physics or real-hardware acceptance test.

Map without opening the motor-controller port:

```bash
python3 raspberry_pi/autonomous_drive.py --config raspberry_pi/config.json --monitor
```

Inspect `lidar_maps/mission.jsonl` and the exported maps. Check obstacle bearing
and measured distances. A slow physical displacement should agree with the
reported pose, including the signs of forward movement and left turns.
Ctrl+C ends monitoring. The monitor never sends motor commands.

After the physical settings are verified, set `hardware_confirmed: true`,
place the rover at the intended mission origin and run:

```bash
python3 raspberry_pi/autonomous_drive.py --config raspberry_pi/config.json --arm
```

Start with the ESP32 in STOP. With a connected receiver, CH5 high and CH6 armed
permit USB navigation; receiver STOP/disarm wins, and radio MANUAL takes over
through the existing interlock. Without a receiver, the USB arm works as in
keyboard control. The runner makes one arming attempt with a zero-command
handshake. A rejected arm, receiver stop, takeover, controller reset or mode
change ends the run; it does not automatically re-arm.

At each station the rover stops. With `operator_confirm_stations: true`, type
`CONTINUE` in the terminal to proceed. Set it false for automatic progression.
Navigation does not operate the excavator. Ctrl+C stops and disarms USB drive.
The firmware's existing 300 ms command watchdog also stops output if the
navigation process stalls or exits without cleanup.

## Maps, faults and limits

Maps are saved every five seconds and at exit as occupancy `.pgm`/`.yaml`,
NumPy `.npz` and JSON pose/path/scan-match metadata. Black pixels are occupied,
white observed free and grey unknown. Unknown space is blocked. In rectangular
LiDAR navigation, old obstacle cells clear after three consecutive observed
free scans through them; unseen obstacles persist. The legacy circular mapper
retains obstacle cells for the run.
A fault attempts zero wheel output before map export or sensor shutdown.

Tracking uses the project's existing bounded point-to-line ICP scan matcher,
seeded by the last LiDAR-measured velocity. Stale scans, insufficient tracking
points, unobservable geometry, low overlap, implausible motion or excessive processing
time stop the mission. Long featureless corridors, symmetric scenes, moving
objects and fast turns can defeat tracking. Stop and restart from a known
origin after a tracking failure. Do not resume a saved map as if localization
were known.

This is local LiDAR odometry and mapping. There is no loop closure, global
relocalization or complete maze exploration. Drift accumulates over longer
runs. Goals outside reachable observed space may stop with NO_PATH, BLOCKED
or the no-progress timeout. The planner does not assume unseen ground is free.

Physical ESP32 telemetry and LiDAR mapping have now been checked. Hardware
directions in autonomous operation, actual speed bounds, stopping clearance and
loaded navigation still require a rover test.


## Installed Pi environment and missing-device troubleshooting

The local `.tools/venv` environment now includes the pinned RPLIDAR driver.
Start the dashboard with that interpreter (plain system `python3` may not have
`rplidar` installed):

```bash
.tools/venv/bin/python raspberry_pi/keyboard_drive.py --config raspberry_pi/config.json
```

An explicit `--device` overrides `controller_port` in the configuration. Without
an override, the configured controller path is used before USB autodetection.
A missing ESP32 no longer prevents the web server or LiDAR preview from
starting. Its connection error is displayed in the page and all driving stays
disarmed; fix the USB connection and restart before driving.

If the scanner preview appears but navigation stays in WAIT_SCAN, inspect the
point count and age above the canvas. There is no angular coverage cutoff.
The uncovered angle is informational; missing returns remain unknown in the map.


## Frame occlusion and narrow passages

Angular coverage does **not** gate scan usability or navigation. The legacy
`lidar_max_gap_deg` setting is accepted for old configurations but is ignored.
Tracking still needs fresh external returns with observable geometry; no
position is fabricated when scan matching fails.

With `lidar_self_mask_enabled: true`, returns **inside** the configured
`body_length_m` by `body_width_m` chassis rectangle are identified as frame
returns. They are excluded from matching, obstacle mapping and live collision
checks. The chassis is drawn grey around the orange position marker. Space
hidden behind it stays grey/unknown, rather than becoming a fictitious wall or
being declared free. Returns outside that rectangle remain real obstacles even
when close. Scanner x/y mounting offsets are applied before classification.
Use the actual body/attachment dimensions for this mask.

With `lidar_rectangular_footprint: true`, the LiDAR runner uses a rectangular
chassis planner with heading states and swept checks for turns. It checks the
actual width and length instead of reserving an oversized circle around every
point. Live rollouts reserve reaction/braking travel along the motion, rather
than blocking every direction around nearby side walls. Unknown cells under a
future chassis footprint remain blocked. The extra clearance margin applies to
observed obstacles. The current physical footprint is known occupied by the
rover itself; no unseen corridor outside it is assumed clear.

The local Pi configuration enables both options, uses 5 cm grid cells and a
3 cm obstacle margin. These are geometry settings, not angular coverage
thresholds. Grid quantization adds clearance beyond the configured margin.
The planner can reject a pivot where straight travel fits, because the chassis
corners need more space while turning. It also tries gentler checked steering
to avoid grid-centre corrections causing needless stops in straight passages.
The older circular planner remains available for other configurations.

ICP trims correspondences within surface-normal groups so corridor end-wall
features survive trimming dominated by long side walls. Bounded millimetre
pose oscillations can settle to their mean; overlap, residual, observability
and maximum-correction checks still apply. A rejected scan holds output at zero.
The mapper may retry the next revolution against the last accepted scan while
its time gap is still valid. A brief hold may resume the existing trip after
a fresh validated pose; a persistent failure cancels it. Neither recovery path
resets the map origin or automatically re-arms a cancelled trip. A corridor with no features that
establish longitudinal position can still stop tracking.


## Freshness and short interruptions

The Pi now processes each LiDAR revolution once. A destination or mode change
can trigger one additional calculation using that scan; repeated polling never
makes an old measurement fresh. Display maps are built at 5 Hz, versioned for
transfer and drawn as cached pixels. Motor decisions continue to use the live
scan, pose and collision grid independently of that display cache.

The physical Pi profile uses **450 ms maximum scan age**, based on live timing
measurements. The reaction/stopping allowance is **850 ms**, covering that age,
the 300 ms firmware command watchdog and additional scheduling allowance. The
extra fixed 250 ms result cutoff and 200 ms processing cutoff have been removed.
The actual measurement must still be within its age budget after processing;
a recently published result cannot refresh an expired scan. The configuration
validator requires reaction time to cover scan age plus the firmware watchdog.

A late or rejected update immediately commands **zero wheel output**. An
existing trip can wait up to `navigation_hold_timeout_s` (600 ms in the current
profile) and resume only when a fresh, validated result arrives for the same
trip, with unchanged ESP32 mode/epoch and a live browser heartbeat. The map
origin is preserved. Long loss, controller reset, receiver takeover, operator
STOP, serial loss or a hard tracking fault cancels the trip and requires an
explicit new start. A hold never replays the old nonzero wheel command.

`lidar_tracking_max_gap_s` (600 ms) limits the spacing of accepted scan references
when a revolution is skipped. This is separate from measurement freshness: a
newly acquired scan may be compared with an older accepted reference, subject
to the same registration quality and motion bounds. Old incoming scans still
cannot authorize movement.

Navigation details now report `processing_s`, `result_age_s`,
`trusted_scan_age_s`, `navigation_hold` and `hold_reason`. The interface labels
brief holds as waiting for fresh LiDAR with the rover stopped.


## Faster cruise and smoother turns

The local rover profile now requests **0.234 m/s** cruise, up 50 percent from
the previous 0.156 m/s. The maximum wheel bound remains 0.25 m/s at the 64/255 autonomous
PWM ceiling. This changes the autonomous target and effort; actual loaded
speed depends on the commissioned PWM/speed scale. Straight cruise settles at
about 60/255 effort, previously about 40/255. Keyboard effort settings are
independent.

LiDAR navigation uses `SmoothFollower` with these local settings (the example
configuration retains its lower cruise and acceleration defaults):

- `navigation_accel_mps2: 0.30`: bounds ordinary changes in forward velocity.
- `navigation_yaw_accel_radps2: 0.8`: bounds ordinary changes in yaw rate.
- `navigation_turn_smoothing_s: 0.25`: smooths noisy steering targets.
- `navigation_lookahead_m: 0.35`: looks farther along the path, increasing
  slightly with speed, while preserving planned corners.
- `navigation_speed_reserve: 1.3`: forecasts wheel speed from the commissioned
  effort/speed scale with a 30 percent reserve and PWM quantization allowance,
  capped at the absolute wheel bound. Continued LiDAR-measured translation and
  rotation are checked separately for coasting and braking.

The previous forward/pivot switch at about 32 degrees is replaced with smooth
arc steering. Large heading changes enter an alignment pivot at 75 degrees and
leave it below 40 degrees, avoiding repeated mode flips around a single angle.
When an arc cannot fit, a collision-checked pivot can retain the ramped yaw
command. Holds, obstacles, arrival, no path and operator stops still command
zero immediately; safety stops are not delayed by acceleration smoothing.

The rectangle planner prefers fully checked straight segments to grid-centre
zigzags. It uses cached heading/turn clearance maps for faster search and can
seed a checked adjacent heading when the nearest lattice heading does not fit.
Configured terminal missions can use a checked reachable prefix toward a goal
whose full footprint is not yet observed. Browser Start accepts an observed safe prefix toward the selected destination
and replans as scans extend the map; a trustworthy pose is still required. None of these paths certifies unknown space as free.

`cruise_mps` and `command_velocity` in navigation status show the cruise target
and accepted linear/yaw command. These are requested values, not encoder feedback.


## Setting a destination in open ground

Waypoint creation no longer requires nearby obstacles, an already observed
free target cell or an existing LiDAR positioning fix. After opening the map,
select a grey target or enter forward/left distances. The blue marker is saved
and labelled as pending until positioning and an observed route are available.

The adapter now assembles complete revolutions from the driver's `iter_measurments` API, including
revolutions with zero accepted external hits. This distinguishes fresh empty
scans from absent data. Empty returns stay unknown; they are not converted to
maximum-range clear rays. The Pi profile's tracking pre-screen is 60 points;
scan matching still checks overlap, residuals and geometric observability.
An initially unobservable scene waits for features and retries rather than
permanently faulting the session. Saved goals survive the wait.

A stopped starting origin is a coordinate definition, not a measured moving
pose. If manual/radio driving occurs before localization is established, the
origin is marked unverified. Reset while stopped before entering another
relative goal or starting. A moving pose is never inferred from PWM commands.

When tracking is valid but only part of a route is observed, the rover may
follow that collision-checked prefix and replan as the map grows. It does not
drive through unknown cells just because the selected destination is there.
A fully featureless field cannot provide LiDAR-only position feedback; actual
travel there needs another source of position/motion feedback. Saving a
waypoint remains possible while that feedback is unavailable.

`lidar_max_m` is separate from waypoint creation. The local scanner configuration
currently accepts returns out to 6 m. Set it to the actual rated range of your
hardware if different: SLAMTEC documents 6 m for A1M8-R4 and earlier, and 12 m
for A1M8-R5. Do not infer the variant from a missing USB connection.
See the [SLAMTEC A1M8 specifications](https://bucket.download.slamtec.com/7fe7e3656e811ab1a645753af40809f05fa7ddcd/LD108_SLAMTEC_rplidar_datasheet_A1M8_v2.4_en.pdf).

## Waiting for an observed route

A fresh localized scan can still have no connected route through observed free
space. This is reported as `WAIT_ROUTE`, separately from a tracking failure.
The rover commands zero speed while replanning for up to
`navigation_route_wait_timeout_s` (10 seconds by default). If no route appears,
navigation stops and retains the destination. The displayed reason distinguishes
an unclear current footprint, an unavailable swept turn and a planning time
budget limit. Actual stale scans still use the shorter tracking recovery timeout.

A temporary planner miss can reuse the remaining part of a previous route to
the same destination only after checking the entire remainder against the latest
map, including chassis clearance and swept turns at corners. Unknown or newly
occupied cells reject the cached route. Starting navigation preserves a valid
preview route for this check.

Small turn deviations can rejoin a recent route within 0.35 m (or two grid
cells on coarser maps), provided the bridge and remainder pass current-map
checks. The last four routes for the same goal are retained through temporary
planning failures; resetting the map or changing the destination clears this
history. A valid recent route is preferred over similar new plans to reduce
steering jitter. A new plan takes priority when it materially shortens the
route or extends observed progress toward the goal.

Nearby corners may be shortened only after checking the shortcut and swept
turns against observed space. The live collision rollout still checks the
actual curved command. If a forward arc lacks stopping clearance, the controller
tries slower arcs with the same curvature before trying gentler steering or a
pivot. Each candidate includes braking checks for current measured motion.
Previous routes never replace a fresh measured pose or authorize motion into
unknown space.

Occupied cells now retain bounds around their actual measured hit positions.
Continuous footprint checks use these conservative bounds and the configured
chassis margin, rather than treating every measured point as a solid 5 cm cell
plus quantization padding. Cells without measured geometry retain the original
conservative cell check. Unknown space is still blocked. The lattice search
also remains conservative; when its starting heading cannot fit, a continuous
checked straight prefix of up to 0.5 m can clear the turning position if it
makes at least 0.1 m of progress toward the destination. It does not pivot into
the nearby obstacle to force a route.

An old obstacle cell clears only after three consecutive complete scan updates
explicitly observe free rays through that cell. A hit in the same scan wins
over all crossing rays, and a scan that does not observe the cell resets its
clearing count. Missing returns and blind sectors never become free by age.

### Automatic excavation, then travel to drop

On the Autonomous tab, save both excavation and drop points and select the
excavation point. Expand **Automatic excavation and travel to drop**. The
commissioned defaults are lower boom **K, 1 s**, close bucket **J, 3.3 s**, raise
boom **I, 1 s**, and unload at drop **L, 3.3 s**. Edit the seconds or directions in the form before starting;
these edits take effect on the next mission without a command or restart.
Confirm the directions, times and starting actuator position, then click
**Start excavation → drop mission**. The normal Start button remains a
navigation-only trip.

At excavation arrival wheels stay neutral. The controller arms the excavator,
waits 0.5 seconds, executes the three timed actions with 0.25-second neutral
pauses, disarms the excavator, then plans and travels to the saved drop point.
Arrival at drop holds the wheels and boom stationary, opens the bucket with **L for 3.3 seconds**, then stops and disarms the mission. Browser heartbeat,
USB mode/epoch, actuator acknowledgement and LiDAR checks remain active;
failure cancels the sequence and requires an explicit restart.

This is timed operation, not actuator position or successful sand pickup
feedback. Return the actuators to the same verified starting position before
each cycle. Form edits last in the current page; a refresh restores defaults.
To change the persistent defaults edit the `dig-*-seconds` value attributes
and direction options in `raspberry_pi/keyboard.html`, then run
`systemctl --user restart cat-rover.service` while stopped and refresh the page.

### Confirmed frame-edge return

On this rover the operator identified the recurring return near body coordinates
x=-0.30 m, y=-0.025 m as the front frame edge (operator front corresponds to
negative body X in the retained harness coordinates). The active local dual
configuration now masks only `[-0.315, -0.05, -0.285, 0.0]`, interpreted as
`[x0,y0,x1,y1]` metres in the robot frame, through `lidar_frame_masks`.
The generic examples leave this calibration empty. The 2 cm obstacle margin
remains unchanged. Masked returns are frame points and do not establish free
space beyond the frame. Recalibrate this patch if the scanner/frame moves;
never use a frame mask to erase an external obstacle.

### Rolling obstacle avoidance

Forward autonomous arcs use a minimum inside/outside speed target ratio of 0.30,
matching the manual 200/60 PWM turn profile. When the requested arc and gentler
or slower versions fail the live sweep, the controller also checks forward
left/right alternatives at three speed scales. Yaw changes stay acceleration
bounded; candidate scoring prefers goal-facing travel and retains the previous
avoidance side when similarly suitable. `AVOID_OBSTACLE` identifies this state.
Every alternative must pass the live scan, observed-map footprint and stopping
checks, including measured LiDAR motion. No path, stale tracking or a fully
blocked sweep still stops the rover. This local search is not guaranteed to
escape a cul-de-sac or discover a route through unobserved space.

### Reverse travel and turning after pickup

`navigation_allow_reverse=true` enables reverse lattice moves and reverse-aware
path following. Targets behind the chassis can be approached backward without
first attempting a 180-degree pivot. Direction hysteresis reduces forward/reverse
switching when scan noise changes the bearing. Rear sweeps use the same observed
map, live-hit, stopping-distance and measured-motion checks as forward sweeps.

When a pickup position is too tight to turn, the planner can select a checked
reverse exit to a position with room for the rotation. A blocked physical turn
also permits a checked straight reverse recovery, limited to 0.5 m from its
recovery origin for that goal and at most 0.10 m/s requested speed. Rear unknown
space or obstacles veto it. The next scan replans from the measured pose; no
blind timed backing command is sent. Firmware retains its neutral reversal
pause and independent wheel PWM ramps. LiDAR tracking, obstacle detection and
operator heartbeat must remain valid throughout the manoeuvre.

### Returning along the outbound track

Accepted LiDAR poses are recorded throughout the current map session, including
navigation and station stops. When returning to a point near that measured
track, the planner first checks its reversed corridor against the current map,
then falls back to lattice search if the corridor is no longer clear. Unknown
cells and new obstacles still veto reversing. Recorded poses are not used as
an excuse to erase an obstacle or mark an unobserved shortcut free.

The display draws the measured travel track as a blue dashed line. Grey remains
unobserved space or the chassis overlay; observed-free cells are retained until
a new map is explicitly created or tracking must be reset. The trail starts
fresh after a service restart or map reset, so only subsequent travel is
available for automatic retracing.

### Minimum turn-in-place effort

The active local dual configuration sets `navigation_min_pivot_pwm=100`.
Nonzero autonomous pivots request at least +/-100 PWM, while stop remains zero.
The stronger wheel-speed request is passed through the full collision sweep
before being sent, including fallback pivots. Wheel firmware still ramps the
physical PWM and preserves its reversal pause. Q/E manual pivots target 200 PWM.
With the current 200 maximum effort, 0.25 m/s wheel scale and 0.4 m track, the
100 PWM pivot corresponds to a modelled 0.625 rad/s. The active configured yaw
bound is 0.65 rad/s to cover that request; actual speed still requires measurement.

### Navigation worker start acknowledgement

Each new worker revision (including station actions and the pickup-to-drop
handoff) has its own 2-second processing timeout. This is independent of the
USB drive's original start time. The worker first publishes a zero-output,
not-ready `PLANNING` acknowledgement, then publishes the finished result.
While waiting for that result the dashboard shows **Planning next leg · rover
stopped** and the supervisor continues neutral USB commands. Motion requires
the matching finished revision, fresh LiDAR and valid USB mode/epoch. A stalled
worker still cancels the mission after the bounded timeout.

### Scan matching after a changing view

If an older keyframe fails ICP acceptance, localization can try the most recent
trusted scan, with the same overlap, residual, observability and motion bounds.
Only a successful bounded match replaces the keyframe. The active rover's
preliminary usable-return threshold is 90 points, while ICP still requires at
least 60 matched returns and the existing geometric checks. A long gap between
accepted scans remains a stop condition; fresh raw scans alone do not restore
an old pose or resume a mission. The error now reports the accepted-scan gap.

### Automatic stopped relocalization after a tracking gap

A lost accepted-scan sequence still cancels motion. The worker can now restore
localization availability in the existing map automatically after the USB
supervisor verifies fresh controller STOP telemetry for one second with no
armed keyboard or active mission. That verification expires after 0.25 seconds
without refresh. It must then obtain three distinct, temporally consistent ICP
matches against the retained trusted scan, each within 2 cm and 1 degree of the
last accepted pose, with overlap >=80% and residual <=2.5 cm. Consecutive recovery
poses must agree within 1 cm and 0.5 degrees. Failed or interrupted checks reset
the recovery count; a moved or unrecognizable scene requires a new origin.

Recovery preserves the map, route history and saved work points, sets measured
velocity to zero, and never resumes the interrupted mission or actuator cycle.
The dashboard reports `RECOVER_LOCALIZATION` while checking and readiness only
after the final successful match. The operator must start the mission again.
USB/hardware faults, inconsistent matches and invalid motion are not silently
cleared by the tracking-gap recovery path.

### Adaptive route from excavation to drop

After raising the boom, the mission replans directly from the rover's current
LiDAR pose to the saved drop point. It does not mandate a reverse distance or
a 360-degree turn. The existing route planner chooses forward or reverse
travel and adds a pivot when the route geometry requires one; each candidate
still has to pass the observed-map, footprint, and live stopping-clearance
checks. A drop point ahead can therefore be reached by continuing forward.

The route and turning direction can change with the saved point and current
heading. If no safe observed route or turn exists, the rover holds stopped and
waits or faults according to the existing navigation limits. This is LiDAR
pose and traction dependent; it is not encoder-closed-loop positioning.
