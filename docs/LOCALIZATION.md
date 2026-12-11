# Competition localization and mission flow

All numbers labelled **assumed** below are sample values from the worked
scenario. They are not calibrations. The example configuration keeps
`hardware_confirmed=false`, `calibration_confirmed=false`,
`measurement_status="MEASURE"`, and `competition_mode=false`; the competition
runtime refuses to arm until those fields and the required camera, tag, and
LiDAR measurements are confirmed.

## Coordinate frames and known work zones

The arena frame is fixed to the rulebook marks. Rulebook X points toward the
excavation end and rulebook Y increases down the drawing. The rover code uses
`+x` forward, `+y` left, and counter-clockwise yaw. `arena_frame.py` converts
between the frames at the boundary:

```text
Rulebook                         Rover frame
(0,0) ── X toward excavation    (0,5) ── +x
  │                                  │
  Y down                            -y

y_internal = 5.0 m - Y_rulebook
```

The dig stops, drop points, start zone, construction zone, excavation
threshold, and berm center are entered in configuration before the run. They
are known planning coordinates, not discovered from the arena. In the sample
profile the pickup points are at rulebook `(8.0,1.0)` and `(8.0,1.6)`, and the
drop robot center is `(1.9,4.2)`. With a bucket extending **assumed** 0.8 m ahead, its tip
reaches an **assumed** berm center `(1.1,4.2)`. The pickup/drop list is ordered
and must alternate. It can be replaced with surveyed points for the actual
course before autonomy is enabled.

## Pose estimation, from boot to motion

```text
wheel encoders ─┐
                ├─ 50 Hz EKF ── arena pose + uncertainty ─┬─ virtual fence
200 Hz MPU gyro ┘       ▲                                  ├─ tag age policy
                        │ late, timestamped AprilTag fix   └─ scan deskew/map
                        │
newest UVC frame ─ AprilTag PnP ─ surveyed tag poses

pitched LiDAR ─ 3D return height ─ ground / rock / crater / unknown
                                      └─ arena obstacle grid + safe planner
```

At boot, the gyro bias is averaged while the rover is still. Encoder distance
and gyro yaw rate predict the EKF state `[x,y,yaw,gyro bias]`. The slip metric
compares encoder-derived turning with gyro turning; slip or stale sensor input
causes a stop. LiDAR returns do not set pose and arena walls are excluded from
the map. The Pi estimates the ESP32-to-Pi clock offset from serial arrival
times, timestamps camera frames at arrival minus the measured camera latency,
and retains one second of EKF history. A delayed tag observation is applied at
its capture time and the prediction history is replayed.

The EKF process-noise default is `(0.002, 0.002, 0.00005, 0.000001)`. Treat
this only as a starting estimate: calibrate it from repeated straight-line
trials on the actual surface, comparing the final position with the encoder
estimate. The current `tag_range_test.py` summarizes a CSV of already-recorded
detection/error observations; it does not collect camera data by itself.

One surveyed AprilTag pose can constrain the rover pose. The sample map places
tags at `(0,0.4)`, `(0,1.6)`, and `(1.0,0)` in rulebook coordinates. At the
sample start `(1.5,1.0)`, facing the excavation end, the first two tags are
each about 1.62 m away. Initial lock requires stable tag observations while
rotating within the start zone. During travel, the EKF may grow to 2.5 m
position standard deviation; the mission faults above that limit. Drive speed is not reduced while no tag is visible. Near a drop, within
1 m of its target, the mission applies a 0.10 m limit; dump self-check also
uses 0.10 m. Dig self-check and transport use the 2.5 m travel limit. The
AprilTag implementation uses calibrated
intrinsics, surveyed tag poses, and measured camera extrinsics. A fix is
rejected outside the tested range. On return, the fixed-rear runtime stops
within that range, turns to view start-zone tags, applies a capture-time fix,
then turns back to its saved route heading. The fix can authorize the imminent
drop for up to 25 seconds only while position uncertainty remains at or below
10 cm; tags seen during the return pivot refresh it. If the measured tag
acceptance range is below 3.5 m, the runtime inserts the configured tag
reacquisition waypoint (sample `(1.5,2.4)`) before each drop. Confirm that
waypoint against surveyed tag positions and the safe route. No tag or unsafe
pivot means stop.
Pan-camera fixes are rejected unless the hard-stop position is known; the
current runtime does not drive a pan servo.

### Worked example (assumed values)

- A 120 mm wheel with 2520 output counts/rev (assumed 7 PPR × 180:1 × both A
  edges; measure on the actual wheel) needs about 13,370 counts for 2 m.
- If encoders place the rover at x=3.50 ±0.20 m and a tag places it at
  3.22 ±0.05 m, the EKF gives much more weight to the tag and the fused x is
  about 3.24 m. A 0.12 s old image at 0.2 m/s is another 0.024 m of travel to
  account for when aligning the observation to the current time.
- Rover `(3.26,1.01)` sees a rock 1.20 m away, 20° right of forward. The
  estimated rock center is about `(4.39,1.42)`. For a 0.20 m rock radius, 0.25
  m half-width, and 0.10 m margin, the side clearance is 0.55 m before adding
  the pose uncertainty inflation used by the map.
- A waypoint at `(4.1,2.5)` is about 61° clockwise as drawn. If the rover is
  found at `(3.55,1.65)` heading 45° clockwise, the waypoint is 1.01 m away at
  57° clockwise, so the heading error is 12° clockwise.
- For the assumed bucket offset and berm above, stop the rover center at
  `(1.9,4.2)` and face the starting-zone wall before dumping.

## Selecting a route and avoiding terrain

The mission sequencer supplies the next absolute pickup or drop coordinate.
The arena-fixed 9.5 m × 5.5 m sample grid has 5 cm cells and a virtual fence
inside the assumed 9 m × 5 m play area. The footprint planner inflates the
rover rectangle by the configured margin, stopping distance, and pose
uncertainty, checks the whole turning footprint, then the smooth follower
tracks a safe A* route. It replans when the route is blocked or the rover is
more than 20 cm off it. The start zone may begin as free because the rulebook
states it contains no obstacles; all other cells begin unknown.

Each LiDAR revolution is de-skewed with interpolated EKF poses. The assumed
mount example is 0.50 m high and 15° nose-down, which sees flat ground about
1.87 m ahead. The scanner fits a ground surface and classifies returns more
than roughly 7 cm below it as craters or more than 10 cm above it as rocks.
These cutoffs and the pitch are sample assumptions, not validated detection
limits. Classifications need repeated scans. Unknown or unobserved ground is
not drivable. Arena-exterior returns are dropped; the virtual fence stops the
rover before the boundary without using a wall as a landmark. In level mode,
crater traversal is blocked. The planner does not preload obstacle positions.

## Dig, carry, and dump

At a pickup coordinate the hands-free sequencer replaces the old operator
CONTINUE prompt. Digging ends after the timed lift and load check; the mission
then navigates to the next drop coordinate before starting a separate dump
sequence. A pickup must be inside the configured excavation zone and
its map cell must be observed free, inside the fence, and unused. If a planned
pickup cell is blocked or used, the runtime can select the nearest already
observed free excavation cell; it does not assume obstacles or mark unknown
ground as clear. It runs self-check, approach, align, timed bucket positioning,
penetration, scoop, HX711 load verification, lift, and transport. At a drop
point it requires a fresh tag fix, positions over the configured berm, dumps,
checks the empty load, and resets. Both bucket channels are commanded
together. Timing is an estimate of actuator position because there is no
position sensor. A missing scale reading, stale tag, blocked cell, excessive
pose uncertainty, or failed load/empty check stops or faults the sequence.
The scale factor and actuator timings in the sample profile must be measured.
A short stale wheel/IMU/runtime exception holds both wheels at zero; after
15 consecutive bad loops it faults.
An invalid encoder interval over 0.5 s and mission sequencer faults still stop
immediately.

## Timing, failures, and operation

Targets are wheel control at 100 Hz, IMU at 200 Hz, controller telemetry and
EKF at 50 Hz, tag detection near 10 Hz, and LiDAR at 5–10 Hz. Camera capture has its
own thread and retains only the newest frame. The run log records state, pose,
uncertainty, command, camera age, and processing stage timings. Clock-offset
and camera-latency values must be measured with the provided tools; no hardware
run or timing distribution is claimed here.

Stale serial telemetry, a controller restart, invalid IMU, stale LiDAR,
uncertain localization above the applicable travel/drop limit, blocked route,
or sensor error leads to zero motion.
The paired USB driver latches a failure, sends stop requests independently to
both controllers, logs and announces failure, then exits. It never reconnects
or resumes, so it cannot silently re-arm. `USBRecoveryPolicy` describes the
requirements for any future resume path, but that path is intentionally absent.
Start the competition process with the commissioned configuration. The page
offers Start and Stop only. After the required verbal declaration to the judge,
click Start; onboard tag localization validates the start-zone pose before the
mission can leave the zone. The browser cannot set the pose or send drive,
route, or implement commands. The diagnostic JSONL log defaults to
`competition_run.jsonl` in the process working directory. Firmware command
watchdogs remain at 300 ms; retain the physical E-stop and judge power-off
procedure.

Camera localization uses measured exposure and calibration. No camera or
vision method can guarantee tag detection under every lighting condition; the
runtime must remain stopped and fail closed when tags cannot be acquired.
Excavation-zone membership comes from the configured arena map and onboard
localization, while LiDAR observes traversable terrain. The camera does not
semantically recognize an excavation region.

## Validation status

The software tests cover coordinate conversions, rectangular arena fencing,
telemetry compatibility, simulated EKF/tag corrections, terrain classification,
mission alternation, and recovery policy. They do not validate motor direction,
encoder counts, sensor wiring, tag accuracy, camera mode or latency, LiDAR
crater detection, load-cell calibration, stopping distance, or a full dig-and-
dump run. Those require the real rover and measured course setup.
