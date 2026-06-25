# Gimbal Assembly Note

## Parts

| Part | File | Description |
|---|---|---|
| Base mount | base_mount.stl | 120x80x6 mm plate. Bolts to drone frame via M3 standoffs. |
| Pitch frame | pitch_frame.stl | Outer U-frame, 100x70 mm footprint, 50 mm arm height. Rotates about the pitch (Y) axis. |
| Roll frame | roll_frame.stl | Inner U-frame, 80x50 mm footprint, 40 mm arm height. Rotates about the roll (X) axis inside the pitch frame. |
| Camera plate | camera_plate.stl | 60x40x4 mm plate with M4 boss. Camera bolts here. |

## Assembly sequence

1. The pitch frame pivots on two M4 shoulder bolts that pass through the base mount's upper standoffs. One servo drives this axis; the other side has a ball bearing.
2. The roll frame pivots inside the pitch frame on the same principle, rotated 90 degrees.
3. The camera plate attaches to the roll frame's inner boss with an M4 bolt.
4. IMU board (MPU-6050) mounts on the camera plate, aligned so X-axis points forward and Z-axis points up.

## Coordinate convention

```
Z up
|
|
+-------> X (roll axis, positive = right wing down)
 \
  Y (pitch axis, positive = nose up)
```

## Print settings (PLA)

- Layer height: 0.2 mm
- Infill: 40% gyroid
- Perimeters: 4
- Supports: yes for the arm bosses on pitch and roll frames
- Material: PLA or PETG. Avoid ABS for small features.

## Notes

The servo horn attaches to the motor mount boss on each frame. The shoulder bolt on the passive side should be a close fit in the frame hole to minimise backlash. Use M3 heat-set inserts in the base plate standoffs rather than threading directly into printed plastic.

Fusion 360 parametric model in progress. STLs generated from `generate_stl.py` using numpy-stl.
