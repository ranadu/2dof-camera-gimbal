# 2-DOF Camera Gimbal: Mechanical Design and IMU-Based Stabilisation

A 2-axis (pitch + roll) camera stabilisation gimbal. The mechanical structure is designed parametrically in CAD and exported as STL. The control system uses an MPU-6050 IMU with a 2-state Kalman filter for attitude feedback, and independent PID loops per axis driving servo PWM. A Python simulation validates the control design before hardware.

This project connects directly to two prior projects: the [IMU attitude estimator](https://github.com/ranadu/imu-attitude-estimator) (same Kalman filter structure, same MPU-6050 noise model) and the 3-DOF helicopter capstone (same PID control philosophy, extended to a physical structure I designed rather than a lab rig I was handed).

---

## Key specifications

| Property | Value |
|---|---|
| Axes | Pitch (Y) + Roll (X) |
| Sensor | MPU-6050 (I2C, direct register reads) |
| Attitude estimation | 2-state Kalman filter: angle + gyro bias |
| Control rate | 200 Hz (Timer2 interrupt) |
| Servo | MG996R, 2.5 kg.cm, 6V |
| Pitch settling time | 0.17 s (15 deg step, 2% band) |
| Roll settling time | 0.15 s (10 deg step, 2% band) |
| Disturbance rejection | 3.47 deg peak for 0.05 N.m step |
| UART telemetry | 115200 baud, 50 Hz, CSV |
| Safety factor (servo vs. 3g shock) | 1.81 |

---

## Project structure

```
2dof-camera-gimbal/
├── README.md
├── geometry/
│   ├── generate_stl.py       # parametric STL generation (numpy-stl)
│   ├── base_mount.stl        # 120x80x6 mm base plate with standoffs
│   ├── pitch_frame.stl       # outer U-frame, pitch axis
│   ├── roll_frame.stl        # inner U-frame, roll axis
│   ├── camera_plate.stl      # 60x40x4 mm plate with camera boss
│   └── assembly_note.md
├── simulation/
│   ├── gimbal_sim.py         # closed-loop PID + Kalman simulation
│   └── gimbal_response.png   # output plot
├── firmware/
│   ├── gimbal_controller.ino # Arduino main file
│   ├── pid.h
│   └── pid.cpp
└── calculations/
    └── motor_torque_sizing.md
```

---

## Running the simulation

```bash
pip install numpy matplotlib numpy-stl
python simulation/gimbal_sim.py
```

Generates `simulation/gimbal_response.png`. The simulation covers three scenarios:

- t = 0-3 s: gimbal holds zero, disturbance torque of 0.05 N.m applied at t = 1 s (simulating a drone motor vibration transient).
- t = 3-6 s: 15 deg pitch command.
- t = 6-10 s: simultaneous 15 deg pitch + 10 deg roll.

IMU noise matches the hardware characterisation from the imu-attitude-estimator project: 2 deg RMS accelerometer, 0.25 deg/s gyro white noise, 0.6 deg/s constant bias estimated online.

---

## Generating the STL geometry

```bash
python geometry/generate_stl.py
```

Parts are generated using numpy-stl with chamfered corners. The Fusion 360 parametric model is in progress and will be linked here when complete.

---

## Flashing the firmware

1. Open `firmware/gimbal_controller.ino` in Arduino IDE 2.x.
2. Place `pid.h` and `pid.cpp` in the same directory (they are already there).
3. Select board: Arduino Uno or Arduino Nano.
4. Connect the MPU-6050 to SDA (A4), SCL (A5), 3.3V, GND.
5. Connect servo signal wires to pins 9 (pitch) and 10 (roll).
6. Upload. Open Serial Monitor at 115200 baud to see live telemetry.

The firmware uses no third-party IMU library. The MPU-6050 driver does direct register reads over I2C (Wire library). The Kalman filter and PID controller are fully self-contained.

---

## Design decisions

**Servos instead of brushless motors.** At this stage, servos are the right call. They are self-contained: driver, encoder, and gear train in one unit. A BLDC gimbal motor needs a FOC driver and encoder or resolver, which is a separate embedded systems project in itself. Servos let the focus stay on the control design.

**Kalman filter instead of complementary filter.** The imu-attitude-estimator project benchmarked both. The complementary filter requires manual tuning of a single alpha coefficient that implicitly trades gyro vs. accelerometer weight. The Kalman filter makes the noise model explicit (Q and R matrices) and simultaneously estimates gyro bias, so no calibration step is needed. The RMS improvement is modest (0.30 deg vs. 0.36 deg) but the architectural cleanliness matters more.

**Cascaded single-axis loops instead of MIMO.** The pitch and roll axes are mechanically coupled through the gimbal geometry, which means cross-axis torques exist during simultaneous slews. A MIMO controller would account for this explicitly. In practice, the coupling is small at low angular rates and the cascaded SISO loops perform well within the expected operating envelope. MIMO is the right next step if cross-axis disturbance rejection becomes a constraint.

**Timer interrupt for control timing.** The control loop runs from a Timer2 ISR at 200 Hz rather than loop() with millis(). This keeps the timing deterministic regardless of Serial print time or any other blocking call in the main loop.

---

## Limitations

- No position encoder on the servo output shaft. The servo's built-in potentiometer gives position feedback within the servo, but the gimbal has no way to verify the actual frame angle independently. Backlash and mechanical compliance mean the true frame angle can differ from the servo command.
- Servo deadband. The MG996R has approximately 1-2 deg of deadband around the neutral position. This sets a floor on steady-state error that the integral term cannot fully eliminate.
- Accelerometer limitation during sustained linear acceleration. The Kalman filter uses the accelerometer as the angle reference. During sustained lateral accelerations (e.g. fast drone banking) the accelerometer cannot distinguish gravity from vehicle acceleration, causing attitude drift. This is the same fundamental limitation noted in the imu-attitude-estimator project.
- Single-axis disturbance model. The simulation applies a disturbance torque only on the pitch axis. In a real airframe, rotor vibration couples into both axes simultaneously.
- STLs are from numpy-stl geometry, not an FEA-validated Fusion 360 model. Wall thicknesses and boss dimensions are reasonable estimates; a proper design review would include stress analysis on the arm roots and servo horn attachment points.

---

## Related projects

- [IMU Attitude Estimator](https://github.com/ranadu/imu-attitude-estimator): the Kalman filter in `gimbal_controller.ino` is a direct port of the C implementation from that project.
- [3-DOF Helicopter Capstone](https://github.com/ranadu/Capstone-project-3-DOF-helicopter): same PID control philosophy; this project extends it to a physical system I designed rather than a university lab rig.
