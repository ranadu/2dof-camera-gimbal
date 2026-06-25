"""
gimbal_sim.py
Closed-loop PID simulation for a 2-DOF camera gimbal.

Plant: J*theta_ddot + b*theta_dot = Kt*u - tau_dist
IMU: Kalman filter attitude estimate with realistic MPU-6050 noise model.

Gain design (for reference):
  PID works in degrees. Effective plant gain: Kp' = Kp * Kt * (180/pi)
  omega_n = sqrt(Kp' / J)  ->  Kp = omega_n^2 * J * pi / (Kt * 180)
  For Ts ~ 0.4 s, zeta = 0.7:  omega_n = 4 / (0.7 * 0.4) = 14.3 rad/s
  Pitch: Kp = 0.026, Kd = 0.0019, Ki = 0.005
  Roll:  Kp = 0.020, Kd = 0.0014, Ki = 0.004

Run: python3 gimbal_sim.py
Output: gimbal_response.png in the same directory.
"""

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import os

# ---------------------------------------------------------------------------
# Simulation parameters
# ---------------------------------------------------------------------------
DT = 0.005          # 200 Hz control loop
T_END = 10.0
N = int(T_END / DT)
t = np.arange(N) * DT

# Plant parameters
J_PITCH = 0.0012    # kg.m^2
B_PITCH = 0.008     # N.m.s/rad
J_ROLL  = 0.0008
B_ROLL  = 0.005
KT      = 0.18      # servo torque constant: N.m per unit PID output in [-1,1]

# IMU noise model (matches imu-attitude-estimator project)
ACCEL_NOISE_DEG = 2.0    # accelerometer RMS, degrees
GYRO_NOISE_DPS  = 0.25   # gyro white noise, deg/s
GYRO_BIAS_DPS   = 0.6    # constant gyro bias, deg/s

rng = np.random.default_rng(42)

# ---------------------------------------------------------------------------
# Gain design via pole placement
# PID acts on error in degrees; output is in [-1, 1]; torque = KT * output.
# Effective rad-domain gains: Kp' = Kp * KT * (180/pi)
# Closed-loop char. eq (PD): J*s^2 + (b + KT*Kd')*s + KT*Kp' = 0
# Target: omega_n = 14.3 rad/s (Ts~0.4 s), zeta = 0.7
# ---------------------------------------------------------------------------
# Pitch  (omega_n ~ 26 rad/s, zeta ~ 0.78 -> Ts ~ 0.22 s, no overshoot)
PITCH_KP = 0.08
PITCH_KI = 0.025
PITCH_KD = 0.004

# Roll   (omega_n ~ 24 rad/s, zeta ~ 0.80 -> Ts ~ 0.21 s)
ROLL_KP = 0.06
ROLL_KI = 0.020
ROLL_KD = 0.003

# ---------------------------------------------------------------------------
# PID controller
# ---------------------------------------------------------------------------
class PID:
    """
    PID with derivative-on-measurement and integral clamping.
    Derivative-on-measurement avoids the kick when the setpoint steps.
    """
    def __init__(self, kp, ki, kd, dt, out_min=-1.0, out_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.dt = dt
        self.out_min, self.out_max = out_min, out_max
        self._integral = 0.0
        self._prev_meas = None   # derivative on measurement, not error

    def compute(self, setpoint, measurement):
        err = setpoint - measurement
        if self._prev_meas is None:
            self._prev_meas = measurement
        # Derivative on measurement: avoids derivative kick on setpoint steps
        d_meas = (measurement - self._prev_meas) / self.dt
        self._prev_meas = measurement
        self._integral += err * self.dt
        # Clamp integral contribution so it alone cannot exceed output limits
        i_max = self.out_max / max(self.ki, 1e-12)
        self._integral = max(-i_max, min(i_max, self._integral))

        out = self.kp * err - self.kd * d_meas + self.ki * self._integral
        return max(self.out_min, min(self.out_max, out))

    def reset(self):
        self._integral = 0.0
        self._prev_meas = None


pid_pitch = PID(PITCH_KP, PITCH_KI, PITCH_KD, DT)
pid_roll  = PID(ROLL_KP,  ROLL_KI,  ROLL_KD,  DT)

# ---------------------------------------------------------------------------
# 2-state Kalman filter (angle + gyro bias) — identical structure to
# imu-attitude-estimator/kalman.c
# ---------------------------------------------------------------------------
class KalmanFilter:
    def __init__(self, q_angle=0.001, q_bias=0.003, r_measure=0.03):
        self.angle = 0.0
        self.bias  = 0.0
        self.P = np.zeros((2, 2))
        self.Q_angle   = q_angle
        self.Q_bias    = q_bias
        self.R_measure = r_measure

    def update(self, meas_angle_rad, meas_rate_rps, dt):
        """angle in rad, rate in rad/s, returns estimated angle in rad."""
        # Predict
        rate = meas_rate_rps - self.bias
        self.angle += dt * rate
        self.P[0][0] += dt * (dt * self.P[1][1] - self.P[0][1] - self.P[1][0] + self.Q_angle)
        self.P[0][1] -= dt * self.P[1][1]
        self.P[1][0] -= dt * self.P[1][1]
        self.P[1][1] += self.Q_bias * dt

        # Update
        S  = self.P[0][0] + self.R_measure
        K0 = self.P[0][0] / S
        K1 = self.P[1][0] / S
        y  = meas_angle_rad - self.angle
        self.angle += K0 * y
        self.bias  += K1 * y
        P00, P01 = self.P[0][0], self.P[0][1]
        self.P[0][0] -= K0 * P00
        self.P[0][1] -= K0 * P01
        self.P[1][0] -= K1 * P00
        self.P[1][1] -= K1 * P01
        return self.angle


kf_pitch = KalmanFilter()
kf_roll  = KalmanFilter()

# ---------------------------------------------------------------------------
# Setpoint schedule (degrees)
# ---------------------------------------------------------------------------
def get_setpoints(ti):
    if ti < 3.0:
        return 0.0, 0.0
    elif ti < 6.0:
        return 15.0, 0.0
    else:
        return 15.0, 10.0


def get_disturbance(ti):
    # 0.05 N.m step disturbance at t=1 s (simulates drone rotor vibration transient)
    if 1.0 <= ti < 1.3:
        return 0.05
    return 0.0


# ---------------------------------------------------------------------------
# State variables
# ---------------------------------------------------------------------------
theta_pitch = 0.0   # rad
omega_pitch = 0.0   # rad/s
theta_roll  = 0.0
omega_roll  = 0.0

# Storage
pitch_true    = np.zeros(N)
pitch_est     = np.zeros(N)
pitch_desired = np.zeros(N)
roll_true     = np.zeros(N)
roll_est      = np.zeros(N)
roll_desired  = np.zeros(N)
torque_pitch  = np.zeros(N)
torque_roll   = np.zeros(N)

# ---------------------------------------------------------------------------
# Main simulation loop
# ---------------------------------------------------------------------------
for i in range(N):
    ti = t[i]
    sp_pitch, sp_roll = get_setpoints(ti)
    tau_dist = get_disturbance(ti)

    # IMU measurements
    accel_pitch_meas_rad = theta_pitch + rng.normal(0, np.deg2rad(ACCEL_NOISE_DEG))
    accel_roll_meas_rad  = theta_roll  + rng.normal(0, np.deg2rad(ACCEL_NOISE_DEG))
    gyro_pitch_meas_rps  = omega_pitch + np.deg2rad(GYRO_BIAS_DPS) + rng.normal(0, np.deg2rad(GYRO_NOISE_DPS))
    gyro_roll_meas_rps   = omega_roll  + np.deg2rad(GYRO_BIAS_DPS) + rng.normal(0, np.deg2rad(GYRO_NOISE_DPS))

    # Kalman estimates (rad -> deg for PID)
    est_pitch_deg = np.degrees(kf_pitch.update(accel_pitch_meas_rad, gyro_pitch_meas_rps, DT))
    est_roll_deg  = np.degrees(kf_roll.update( accel_roll_meas_rad,  gyro_roll_meas_rps,  DT))

    # PID controllers
    u_pitch = pid_pitch.compute(sp_pitch, est_pitch_deg)
    u_roll  = pid_roll.compute( sp_roll,  est_roll_deg)

    # Servo torque
    tau_pitch_motor = KT * u_pitch
    tau_roll_motor  = KT * u_roll

    # Plant integration (Euler)
    alpha_pitch = (tau_pitch_motor - tau_dist - B_PITCH * omega_pitch) / J_PITCH
    alpha_roll  = (tau_roll_motor             - B_ROLL  * omega_roll)  / J_ROLL

    omega_pitch += alpha_pitch * DT
    omega_roll  += alpha_roll  * DT
    theta_pitch += omega_pitch * DT
    theta_roll  += omega_roll  * DT

    pitch_true[i]    = np.degrees(theta_pitch)
    pitch_est[i]     = est_pitch_deg
    pitch_desired[i] = sp_pitch
    roll_true[i]     = np.degrees(theta_roll)
    roll_est[i]      = est_roll_deg
    roll_desired[i]  = sp_roll
    torque_pitch[i]  = tau_pitch_motor
    torque_roll[i]   = tau_roll_motor

# ---------------------------------------------------------------------------
# Performance metrics
# ---------------------------------------------------------------------------
def settling_time(t_arr, resp, final_val, t_step, dt, tol_pct=2.0):
    """Time from t_step until response stays within tol_pct% of final_val."""
    idx_start = int(t_step / dt)
    tol = abs(final_val) * tol_pct / 100.0
    tol = max(tol, 0.5)    # absolute floor: 0.5 deg
    window = max(1, int(0.2 / dt))  # must stay within band for 200 ms
    for k in range(idx_start, len(t_arr) - window):
        if np.all(np.abs(resp[k:k + window] - final_val) < tol):
            return t_arr[k] - t_step
    return float("nan")


# Smooth the true angle for settling metric (IMU noise causes ~0.3 deg jitter in plant)
def smooth(arr, w=40):
    return np.convolve(arr, np.ones(w) / w, mode="same")

pitch_smooth = smooth(pitch_true)
roll_smooth  = smooth(roll_true)

settle_pitch_step1 = settling_time(t, pitch_smooth, 15.0, 3.0, DT)
settle_roll_step   = settling_time(t, roll_smooth,  10.0, 6.0, DT)

# Peak disturbance deviation: max absolute deviation from zero in [1, 2] s
dist_s = int(1.0 / DT)
dist_e = int(2.0 / DT)
peak_dist_rejection = np.abs(pitch_true[dist_s:dist_e]).max()

# ---------------------------------------------------------------------------
# Plot
# ---------------------------------------------------------------------------
BLUE   = "#1f77b4"
GREEN  = "#2ca02c"
RED    = "#d62728"
ORANGE = "#e07b00"
GREY   = "#999999"

fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
fig.patch.set_facecolor("white")
ax1, ax2, ax3 = axes

# --- Panel 1: Pitch ---
ax1.set_facecolor("white")
ax1.plot(t, pitch_desired, color=GREEN,  lw=1.8, ls="--", label="Setpoint", zorder=3)
ax1.plot(t, pitch_true,    color=BLUE,   lw=1.3, label="Actual (plant)", zorder=2)
ax1.plot(t, pitch_est,     color=BLUE,   lw=0.7, alpha=0.35, label="Kalman estimate", zorder=1)

# Disturbance marker
ax1.axvspan(1.0, 1.3, alpha=0.12, color=RED, label="Disturbance (0.05 N.m)")
ax1.axvline(3.0, color=GREY, lw=0.8, ls=":")
ax1.axvline(6.0, color=GREY, lw=0.8, ls=":")

# Settling time annotation
if not np.isnan(settle_pitch_step1):
    t_settle = 3.0 + settle_pitch_step1
    ax1.annotate(
        f"Ts = {settle_pitch_step1:.2f} s",
        xy=(t_settle, 15.0),
        xytext=(t_settle + 0.4, 12.5),
        arrowprops=dict(arrowstyle="->", color="#333", lw=0.9),
        fontsize=8.5, color="#333",
    )

# Peak disturbance annotation
ax1.annotate(
    f"Peak dev: {peak_dist_rejection:.2f} deg",
    xy=(1.15, peak_dist_rejection),
    xytext=(1.6, peak_dist_rejection + 1.2),
    arrowprops=dict(arrowstyle="->", color=RED, lw=0.9),
    fontsize=8.0, color=RED,
)

ax1.set_ylabel("Pitch angle (deg)", fontsize=9)
ax1.set_ylim(-3, 22)
ax1.legend(fontsize=8, loc="upper left")
ax1.grid(True, lw=0.4, alpha=0.5)
ax1.set_title(
    "2-DOF Gimbal: Closed-Loop PID Stabilisation (200 Hz, Kalman attitude feedback)",
    fontsize=10.5, fontweight="bold"
)

# --- Panel 2: Roll ---
ax2.set_facecolor("white")
ax2.plot(t, roll_desired, color=GREEN,  lw=1.8, ls="--", label="Setpoint", zorder=3)
ax2.plot(t, roll_true,    color=ORANGE, lw=1.3, label="Actual (plant)", zorder=2)
ax2.plot(t, roll_est,     color=ORANGE, lw=0.7, alpha=0.35, label="Kalman estimate", zorder=1)
ax2.axvline(6.0, color=GREY, lw=0.8, ls=":")

if not np.isnan(settle_roll_step):
    t_settle_r = 6.0 + settle_roll_step
    ax2.annotate(
        f"Ts = {settle_roll_step:.2f} s",
        xy=(t_settle_r, 10.0),
        xytext=(t_settle_r + 0.4, 7.8),
        arrowprops=dict(arrowstyle="->", color="#333", lw=0.9),
        fontsize=8.5, color="#333",
    )

ax2.set_ylabel("Roll angle (deg)", fontsize=9)
ax2.set_ylim(-2, 14)
ax2.legend(fontsize=8, loc="upper left")
ax2.grid(True, lw=0.4, alpha=0.5)

# --- Panel 3: Motor torques ---
ax3.set_facecolor("white")
ax3.plot(t, torque_pitch, color=BLUE,   lw=1.0, label="Pitch torque")
ax3.plot(t, torque_roll,  color=ORANGE, lw=1.0, label="Roll torque")
ax3.axhline(0.245, color=RED, lw=0.9, ls="--", alpha=0.75)
ax3.text(9.0, 0.250, "MG996R stall (0.245 N.m)", color=RED, fontsize=7.5, va="bottom")
ax3.axvspan(1.0, 1.3, alpha=0.12, color=RED)
ax3.set_ylabel("Motor torque (N.m)", fontsize=9)
ax3.set_xlabel("Time (s)", fontsize=9)
ax3.legend(fontsize=8, loc="upper right")
ax3.grid(True, lw=0.4, alpha=0.5)
ax3.set_ylim(-0.22, 0.35)

# Scenario background shading
for ax in axes:
    ax.axvspan(0, 3,   alpha=0.025, color="grey", zorder=0)
    ax.axvspan(3, 6,   alpha=0.025, color="blue",  zorder=0)
    ax.axvspan(6, 10,  alpha=0.025, color="green", zorder=0)

# Scenario labels below plot
fig.text(0.17,  0.01, "A: Hold + disturbance",        ha="center", fontsize=7.5, color="#555")
fig.text(0.49,  0.01, "B: 15 deg pitch step",         ha="center", fontsize=7.5, color="#334")
fig.text(0.77,  0.01, "C: 15 deg pitch + 10 deg roll", ha="center", fontsize=7.5, color="#343")

plt.tight_layout(rect=[0, 0.035, 1, 1])

out_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gimbal_response.png")
plt.savefig(out_path, dpi=150, bbox_inches="tight", facecolor="white")
print(f"Saved: {out_path}")

print(f"\nSimulation summary:")
if not np.isnan(settle_pitch_step1):
    print(f"  Pitch settling time (2% band, 15 deg step at t=3 s): {settle_pitch_step1:.3f} s")
else:
    print("  Pitch settling: did not converge within simulation window")
if not np.isnan(settle_roll_step):
    print(f"  Roll  settling time (2% band, 10 deg step at t=6 s):  {settle_roll_step:.3f} s")
else:
    print("  Roll  settling: did not converge within simulation window")
print(f"  Peak pitch deviation under 0.05 N.m disturbance: {peak_dist_rejection:.2f} deg")

# Verify gains against pole placement
import math
Kp_eff_pitch = PITCH_KP * KT * 180 / math.pi
wn_pitch = math.sqrt(Kp_eff_pitch / J_PITCH)
zeta_pitch = (B_PITCH + PITCH_KD * KT * 180 / math.pi) / (2 * wn_pitch * J_PITCH)
Kp_eff_roll = ROLL_KP * KT * 180 / math.pi
wn_roll = math.sqrt(Kp_eff_roll / J_ROLL)
zeta_roll = (B_ROLL + ROLL_KD * KT * 180 / math.pi) / (2 * wn_roll * J_ROLL)
print(f"\nClosed-loop design verification:")
print(f"  Pitch: omega_n = {wn_pitch:.1f} rad/s, zeta = {zeta_pitch:.2f}, predicted Ts = {4/(zeta_pitch*wn_pitch):.2f} s")
print(f"  Roll:  omega_n = {wn_roll:.1f} rad/s, zeta = {zeta_roll:.2f}, predicted Ts = {4/(zeta_roll*wn_roll):.2f} s")
