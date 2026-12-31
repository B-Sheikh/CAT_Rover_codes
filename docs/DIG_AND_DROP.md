# Dig-and-drop mission

Dashboard → **Full autonomy**. The rover locks onto AprilTags 0 and 1, drives to the
dig spot, lowers the boom, closes the bucket, raises the boom, drives to the berm,
opens the bucket, repeats for each round, and returns to the start.

All positions use the competition drawing: X metres right and Y metres down from the
top-left (start) corner.

## Before the first run

1. Calibrate the camera (same tab). The mission is blocked until this is done.
2. Arm the excavator by hand and check the directions: **I** lowers the boom, **J**
   closes the bucket, **K** raises, **L** opens. If one is opposite, swap that motor's
   two wires. Time each movement and enter the seconds. There are no position sensors.
3. Measure *bucket distance*: from the LiDAR centre forward to where the bucket digs.
4. Check `body_length_m` and `body_width_m`. They must include anything that sticks out
   at the height of the rocks.
5. Run the **rehearsal** first. It drives the same route with boom and bucket off.

## What the LiDAR can and cannot do

- It must be level and **lower than the top of the rocks** (30 cm), or it looks over them.
- It needs walls or large objects within 6 m to track position.
- It cannot see craters. Only the ones typed into the crater list are avoided; the
  rover keeps 8 cm extra around them to allow for position error.

## The rover's own body

`lidar_frame_masks` lists fixed areas `[x0, y0, x1, y1]` in metres from the LiDAR (x forward,
y left) where the LiDAR sees the rover itself. They are ignored and drawn grey. Measured
on 30 Dec 2026: `[-0.35, -0.25, 0, 0.25]`. If parts are moved, measure again. The
body also hides about a third of the view to the rear, so the rover knows
what is behind it only from what it saw earlier.

## Saved map

After every dig and drop, and at the end, the LiDAR map is written to
`raspberry_pi/saved_map.json` with the rover's own holes. The next run uses it only if
the tag and arena measurements are unchanged and fresh scans agree with it. Objects that
moved are cleared when the LiDAR looks through their old place. **Clear saved map**
deletes it.

## Without reverse

Routes contain only straights, curves and swings around a stopped side
(`forward_route.py`). The rover drives into a work spot only after it has found a
complete way out again.
