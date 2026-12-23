# AprilTag navigation on open ground (9 x 5 m virtual boundary)

`open_space_mode: true` in `config.dual.json` fences the rover inside
`arena_width_m` x `arena_height_m` in software. No walls are needed. AprilTags,
wheel encoders and the gyro give the position; the LiDAR only looks for obstacles.
The rover stops if its body, plus the current position uncertainty, would leave
the area. **The fence works only during the Full autonomy mission, not in keyboard
driving.** Keep the motor power cutoff in someone's hand.

## Set up the ground

Origin = start corner. X runs along the 9 m side, Y along the 5 m side to the right
of X. Stand both 36h11 tags (0.20 m black square, centre 0.30 m high) upright:

| Tag | X | Y | Faces |
|---|---|---|---|
| 0 | 0.5 m | 0 | along +Y, into the area |
| 1 | 0 | 0.5 m | along +X, into the area |

Start with the rover pointing along +X at about X 1.4, Y 0.7, so the rear webcam sees
tag 1. The area must be empty: ground the LiDAR has not seen is assumed clear, and a
level LiDAR cannot see holes or objects below its beam.

## Measure once, in this order

```
.venv/bin/python scripts/commission.py encoders                      # push 1 m by hand, motor power off
.venv/bin/python scripts/commission.py intrinsics --square 0.025     # 9x6 inner-corner checkerboard
.venv/bin/python scripts/commission.py mount --tag 1 --x 1.4 --y 0.5 # rover parked at that pose, facing +X
.venv/bin/python scripts/commission.py confirm
```

These never move a motor. Then open Full autonomy, check the survey values and start.
`camera_latency_s` 0.08 and the PWM limits 60..170 are starting estimates.

## Limits

Tags are usable to about 3-4 m. Beyond that the rover relies on encoders and gyro, so
error grows until it returns. In simulation with wheel slip the worst error was below 0.3 m;
real ground may be worse. The mission stops when estimated uncertainty exceeds 0.45 m.

## Excavator board does not accept commands

If the page says the board "sends telemetry but does not accept USB commands", the
Pi-to-ESP32 receive line is blocked. Unplug anything on that board's RX0/GPIO3 (the
iBUS signal belongs on GPIO23), then try another USB data cable or board. The wheels
still work meanwhile. Verify with esptool `chip-id`; uploads fail for the same reason.

## Which board is which

The dashboard identifies each USB device from its data at startup and when you press **Rescan USB**, so
cables may use any socket. To list them yourself, stop the dashboard and run
`.venv/bin/python raspberry_pi/usb_roles.py`.
