# Pitch Servo Torque Sizing

## System parameters

| Parameter | Value |
|---|---|
| Camera mass | 100 g |
| Camera CG offset from pitch pivot | 30 mm |
| Pitch frame mass | 80 g |
| Frame CG offset from pivot | 20 mm |
| Design shock load | 3g (drone landing) |
| Pitch axis inertia | J = 0.0012 kg m^2 |
| Required settling time | 0.4 s |

---

## 1. Static holding torque at 3g shock

The worst-case static torque occurs when the gimbal is horizontal (maximum gravity moment arm) during a 3g shock event.

```
tau_camera = m_cam * a_shock * r_cam
           = 0.100 kg * (3 * 9.81 m/s^2) * 0.030 m
           = 0.088 N.m

tau_frame  = m_frame * a_shock * r_frame
           = 0.080 kg * (3 * 9.81 m/s^2) * 0.020 m
           = 0.047 N.m

tau_static_total = 0.088 + 0.047 = 0.135 N.m
```

---

## 2. Dynamic torque for 0.4 s settling

For a simple angular step of ~15 deg, the peak angular acceleration can be estimated from the PID closed-loop response. Using the dominant second-order approximation:

```
omega_n = 4 / (zeta * Ts)   [2% settling criterion]
        = 4 / (0.7 * 0.4)
        = 14.3 rad/s

Peak angular acceleration (no-load estimate):
alpha_peak = omega_n^2 * theta_step
           = (14.3)^2 * (15 * pi/180)
           = 204.5 * 0.262
           = 53.6 rad/s^2

tau_dynamic = J * alpha_peak
            = 0.0012 * 53.6
            = 0.064 N.m
```

---

## 3. Combined peak torque requirement

The static and dynamic loads do not peak simultaneously. The bounding case is during a rapid slew under a 1g gravity load:

```
tau_gravity_1g = 0.100 * 9.81 * 0.030 + 0.080 * 9.81 * 0.020
               = 0.0294 + 0.0157
               = 0.045 N.m

tau_peak_slew = tau_dynamic + tau_gravity_1g
              = 0.064 + 0.045
              = 0.109 N.m
```

The 3g shock is a transient, not concurrent with a slew. The governing case is max(0.135, 0.109) = **0.135 N.m** (static 3g hold).

---

## 4. Servo selection: MG996R

Rated stall torque at 6 V: **2.5 kg.cm = 0.245 N.m**

```
Safety factor = tau_servo / tau_required
              = 0.245 / 0.135
              = 1.81
```

A safety factor of 1.8 is acceptable for a prototype. Production would target >= 2.0, which could be achieved by:
- Reducing camera offset (move CG closer to pivot)
- Selecting a higher-torque servo (e.g. MG946R at 3.5 kg.cm)

---

## 5. Dynamic bandwidth check

At 6 V, the MG996R has no-load speed of approximately 0.17 s/60 deg = 352 deg/s.

The maximum servo angular velocity under PID control is bounded by the no-load speed. At 200 Hz loop rate:

```
Max servo rate contribution per step = 352 deg/s * 0.005 s = 1.76 deg/step
```

For a 15 deg step, slew time floor is approximately 15 / 352 = 0.043 s, well below the 0.4 s settling requirement. The settling time is dominated by the closed-loop dynamics, not the servo speed limit. This is consistent with the simulation results.

---

## 6. Summary

| Requirement | Value | MG996R | Pass? |
|---|---|---|---|
| Static holding at 3g | 0.135 N.m | 0.245 N.m | Yes (SF = 1.81) |
| Dynamic peak (slew) | 0.109 N.m | 0.245 N.m | Yes (SF = 2.25) |
| Speed for 0.4 s settling | 352 deg/s req. met | 352 deg/s | Yes |

The MG996R is an appropriate choice for this prototype. The torque margin under the 3g shock case is the binding constraint, not the dynamic slew requirement.
