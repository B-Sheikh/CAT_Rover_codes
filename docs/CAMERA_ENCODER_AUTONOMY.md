# CAT competition arena and full autonomy setup

The **Full autonomy** tab uses four surveyed AprilTag 36h11 markers for absolute pose, wheel encoders and the MPU‑6050 for motion between fixes, and pitched LiDAR for traversable ground and obstacle checks. The arena perimeter is a software boundary from the surveyed arena geometry. LiDAR returns near the perimeter are excluded from the arena map.

## Arena coordinates from the diagram

Stand at the top-left corner shown in the rulebook diagram. That corner is (0, 0). X increases toward excavation, Y increases down the diagram toward the construction corner, and Z is height above the sand. Use metres.

| Feature | Nominal limits |
| --- | --- |
| Arena | X 0–9 m, Y 0–5 m |
| Start | X 0–2 m, Y 0–2 m |
| Obstacle stretch | X 2–7.5 m, 5.5 m along X |
| Excavation | X 7.5–9 m, Y 0–5 m |
| Construction | X 0–2 m, Y 3.5–5 m |
| Scored berm target | 1.25 m along X × 0.90 m along Y, centred on the judge-marked point |

The diagram's written dimensions define the nominal profile. The 2 m start zone was interpreted as a square. The diagram is schematic, and the rulebook describes the 9 × 5 m measurements as approximate. Confirm the physical extents, the zone markings and that start-zone interpretation at the pre-task briefing. If they differ, enter the surveyed dimensions and zones in the running Pi profile before declaring autonomy. The supplied service uses `raspberry_pi/config.wheel-test.json`. The example profiles contain the same nominal geometry. The app requires the measured berm centre and discovers rocks and craters from rover sensors during the run.

## Print and mount four tags

Print [the four-page A4 tag sheet](CAC_AprilTags_36h11.pdf) single-sided at **100% / Actual size**. Check the 50 mm scale bar and measure the edge-to-edge width of the outside black square. The nominal black square is **160 mm × 160 mm** with 20 mm of white margin on each side. Cut at the outline and mount one tag per matte, non-sharp 200 × 210 mm backing. The small digit is in a separate strip above the white margin. Keep the printed top upright. The detector uses the black-square dimension, including the black border and excluding the white margin.

| ID | Approved mounting segment | Nominal centre (X, Y, Z) m | Face direction |
| --- | --- | --- | --- |
| 0 | Top start wall, near the origin | (0.50, 0.00, 0.40) | Into the arena, toward +Y |
| 1 | Top start wall, farther along X | (1.50, 0.00, 0.40) | Into the arena, toward +Y |
| 2 | Left start wall, near the origin | (0.00, 0.50, 0.40) | Into the arena, toward +X |
| 3 | Left start wall, farther along Y | (0.00, 1.50, 0.40) | Into the arena, toward +X |

These are proposed positions for the two marked starting-zone frame segments. Get the judges' approval, use removable tape or clamps to mount, and measure the centres of the actual printed faces after mounting. Leave the white margins visible and keep the boards flat to their assigned walls. At the proposed height each board spans Z 0.30–0.51 m, within the rulebook's 0.60 m height limit and 25 × 25 cm marker limit. Declare the mounts at inspection, install during assigned setup, and remove them at takedown. The organizers can direct alternate placement within the allowed segments.

The supplied `Downloads/tags` PNGs are also 36h11 IDs 0–3. Their labels specify a 200 mm black square, and the running dashboard prefills 0.200 m for that set. Measure after printing because the PNGs have no embedded print scale. At a 200 mm black-square scale, the full PNG is 300 mm wide. Trim the backing within the 250 × 250 mm competition limit while preserving a white margin, or print the PNG at a smaller scale and enter its new measured black width.

The repository's four separate 160 mm numbered PNGs are in [docs/apriltags](apriltags). The camera reads each tag's embedded ID and links it to the corresponding survey row. The number above the pattern helps identify the physical sheets during setup. Open **Full autonomy** to check detected IDs in the live preview while disarmed.

The reproducible generator uses OpenCV contrib (the rover vision dependency), Pillow, and ReportLab. Run it from the repository with:

```bash
.venv/bin/python scripts/generate_apriltags.py --output docs/CAC_AprilTags_36h11.pdf --png-dir docs/apriltags
```

## Enter the measured data

In **Full autonomy**, enter the following before declaring the run and clicking **Start mission**.

| Field | What to measure |
| --- | --- |
| Tags 0–3 | X, Y, Z of each black square's centre. The wall and inward orientation are set by the ID. |
| Black tag width | Actual measured black square side, in metres. Enter 0.160 if the print measures 160 mm. |
| Berm centre X and Y | Centre of the judge-marked 1.25 × 0.90 m target. The image does not specify its coordinates. |
| Discharge forward / left | The displacement from the rover centre to where material lands at dumping height, in metres along the body axes. Use signed values measured with the actual boom and bucket setup. |
| Drop heading | Heading at the drop point, in degrees clockwise from arena +X. +X is 0°, +Y is 90°, and −X is 180°. |
| Excavation and drop ΔX/ΔY | For each tag, subtract its measured X and Y from the desired **rover centre** at each stop. Measure along the arena axes. The four estimates of each stop must agree within 0.15 m. The controller averages them. |
| Survey confirmation | Verify the physical arena, mounting geometry, berm location and discharge measurements before checking this box. |
| Rounds / time limit | Number of planned completed cycles and the time available at Start. The rules allow 600 s in prelims and 900 s in the finale. Set `competition_run_limit_s` on the Pi to the approved limit for the phase. |

For example, with Tag 0 at (0.50, 0.00) and an excavation stop at (8.25, 2.50), enter **(+7.75, +2.50)** for that tag's excavation offsets. If the judge-marked berm centre were (1.00, 4.25), a measured discharge 0.45 m forward with zero lateral offset and a 180° drop heading would put the rover centre at **(1.45, 4.25)**. Tag 0's drop offsets would then be **(+0.95, +4.25)**. These positions illustrate the arithmetic. Use the actual field and rover measurements.

The code checks that the rover centre is in the excavation zone before pickup and in the construction zone before unloading. It projects the measured discharge offset from the rover's actual pose and checks that the projected point is inside the berm target. These checks do not measure where the sand actually lands or its volume.

## Pi commissioning before field use

Keep the Pi calibration separate from the run survey. Commission the dual ESP32 roles and verify wheel directions, count scaling, chassis dimensions, track width, braking and usable speed, gyro yaw polarity, and firmware AUTO enablement. Provide the camera calibration file at the measured resolution, exposure, frame rate, frame latency, and maximum reliable tag range. Provide the rear camera's transform relative to the rover body. In that transform the OpenCV optical axes are image-right, image-down and forward through the lens, while the rover body uses forward, left and up. Measure LiDAR offset, nose-down pitch and its height above sand. Verify boom and bucket directions and travel times in `competition_recipe` using the measured equipment.

Only after commissioning set `hardware_confirmed` and `calibration_confirmed` to true, `measurement_status` to `CONFIRMED`, `competition_mode` to true, `camera` to `usb`, and `lidar_mode` to `pitched`. Confirm the firmware wheel calibration separately. The proposed marker locations and unmeasured hardware values do not arm the rover.

For selected starting poses that face away from the tags, the rulebook permits localization setup by remote control **within the starting zone**. Align the rear camera with the markers within that zone, stop, then follow the judge's declaration procedure. The rover estimates gyro bias while stationary and waits for a stable onboard tag lock after Start.

## Run and inspection reminders

- For full autonomy, verbally declare to the Mission Control Judge before starting, then remain hands-free through travel, excavation, return and dumping. Announce completion or failure. A qualifying cycle is worth 450 points. The 600-point criteria require at least two cycles, hands-free control throughout the run and scored berm construction.
- Telerobotic operation is NLOS. Use the dashboard handoff after the required completion or failure announcement. For an emergency use the physical stop. The software **Force stop** commands both motor controllers and does not disconnect battery power.
- Avoid rocks and craters in the obstacle zone. Carry sand from the excavation zone to the target. The nominal diagram contains no loaded obstacle coordinates. Do not transmit judge-assigned orientation or obstacle observations to the rover during the autonomous run.
- Inspection also covers the COTS physical E‑STOP, energy logger and its wiring, communications, the 80 kg limit including navigation aids, and the stowed size limit of 1.5 × 0.75 × 0.75 m. The rulebook also prohibits compass-based and GPS navigation, ultrasonic proximity sensors, and touch sensing for obstacle avoidance. The rover's MPU‑6050 path uses gyro data.
- Follow the assigned network and camera limits. The rulebook requires WPA2/WPA3 and the assigned SSID, with the 2.4 GHz channel at 20 MHz if used. It limits average data utilization to 4 Mbps and treats onboard cameras separately from the scored arena camera feeds.
