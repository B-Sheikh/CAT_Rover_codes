# Autonomy with only the wheel ESP32

For use while role 2 (encoders, gyro, excavator) is missing and the wheels cannot
reverse. These settings in `raspberry_pi/config.dual.json` select it:

| Setting | Effect |
| --- | --- |
| `forward_only: true` | No reverse anywhere. Q/E and autonomous turns stop one side and drive the other. S only stops. |
| `keyboard_reverse: true` | Dashboard keys use reverse normally: S backs up, Q/E spin on the spot. Autonomy stays forward-only. |
| `lidar_odometry: true` | The LiDAR measures travel and turning in place of encoders and gyro. |

Set `forward_only` to `false` once every wheel reverses, and `lidar_odometry` to
`false` once a commissioned role 2 board is back, then restart `cat-rover`.

## What it needs

- Wheel ESP32, LiDAR and webcam on USB.
- Walls, boxes or furniture within 6 m of the LiDAR, around the whole route. At least
  120 returns per turn are required. On bare open ground the rover stops.
- The LiDAR at the rover centre, or its measured `lidar_x_m` / `lidar_y_m`.
- AprilTags 0 and 1 at their entered positions, and a rear-facing camera.

There is no digging or dumping: those outputs are on role 2.

## Behaviour

- The first tag sighting sets the arena position. Tags correct it whenever they are visible.
- If LiDAR tracking fails, wheel power goes to zero while it searches near the last
  position for up to 4 s. Then the mission ends.
- The route is start, excavation zone, dump zone, start. The excavation stop is 0.2 m
  further from the edge than usual, to leave room to turn around.
- Start with a tag in the camera picture. The rover does not search for one.

`tests/test_wheel_board_only.py` simulates the calibration and complete tours.
