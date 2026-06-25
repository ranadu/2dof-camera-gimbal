/*
 * gimbal_controller.ino
 * 2-DOF camera gimbal: MPU-6050 IMU + Kalman filter + dual PID + servo PWM
 *
 * Hardware:
 *   - Arduino Uno / Nano
 *   - MPU-6050 on I2C (SDA=A4, SCL=A5)
 *   - Pitch servo on pin 9, roll servo on pin 10
 *   - UART at 115200 baud for telemetry
 *
 * Control loop rate: 200 Hz (5 ms), driven by Timer2 interrupt.
 * Attitude estimate: 2-state Kalman filter (angle + gyro bias) per axis.
 * Servo output range: 1000-2000 us (standard RC PWM).
 */

#include <Wire.h>
#include <Servo.h>
#include "pid.h"

// ---------------------------------------------------------------------------
// Pin and servo configuration
// ---------------------------------------------------------------------------
#define PIN_SERVO_PITCH   9
#define PIN_SERVO_ROLL    10

#define SERVO_MID_US      1500    // neutral position (microseconds)
#define SERVO_RANGE_US    500     // +/- range from neutral

// ---------------------------------------------------------------------------
// PID gains  (Kp, Ki, Kd, outMin, outMax, sampleTimeMs)
// ---------------------------------------------------------------------------
#define PITCH_KP    0.08f
#define PITCH_KI    0.025f
#define PITCH_KD    0.004f

#define ROLL_KP     0.06f
#define ROLL_KI     0.020f
#define ROLL_KD     0.003f

#define SAMPLE_MS   5.0f

// ---------------------------------------------------------------------------
// Setpoints (degrees). Change at runtime via Serial if desired.
// ---------------------------------------------------------------------------
volatile float g_pitch_setpoint = 0.0f;
volatile float g_roll_setpoint  = 0.0f;

// ---------------------------------------------------------------------------
// MPU-6050 register map (direct, no library)
// ---------------------------------------------------------------------------
#define MPU_ADDR        0x68
#define REG_PWR_MGMT_1  0x6B
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A    // DLPF
#define REG_GYRO_CFG    0x1B
#define REG_ACCEL_CFG   0x1C
#define REG_ACCEL_XOUT  0x3B   // first of 14 bytes (accel x/y/z, temp, gyro x/y/z)

#define ACCEL_SCALE     16384.0f  // LSB/g for FS=2g
#define GYRO_SCALE      131.0f    // LSB/(deg/s) for FS=250 dps

// ---------------------------------------------------------------------------
// Kalman filter state (one per axis)
// ---------------------------------------------------------------------------
struct KalmanState {
    float angle   = 0.0f;
    float bias    = 0.0f;
    float P[2][2] = {{0, 0}, {0, 0}};
    // Noise tuning — matches Python simulation
    const float Q_angle   = 0.001f;
    const float Q_bias    = 0.003f;
    const float R_measure = 0.03f;
};

static KalmanState kf_pitch;
static KalmanState kf_roll;

float kalman_update(KalmanState &kf, float new_angle, float new_rate, float dt)
{
    // Predict
    float rate = new_rate - kf.bias;
    kf.angle  += dt * rate;

    kf.P[0][0] += dt * (dt * kf.P[1][1] - kf.P[0][1] - kf.P[1][0] + kf.Q_angle);
    kf.P[0][1] -= dt * kf.P[1][1];
    kf.P[1][0] -= dt * kf.P[1][1];
    kf.P[1][1] += kf.Q_bias * dt;

    // Update
    float S  = kf.P[0][0] + kf.R_measure;
    float K0 = kf.P[0][0] / S;
    float K1 = kf.P[1][0] / S;
    float y  = new_angle - kf.angle;

    kf.angle += K0 * y;
    kf.bias  += K1 * y;

    float P00 = kf.P[0][0];
    float P01 = kf.P[0][1];
    kf.P[0][0] -= K0 * P00;
    kf.P[0][1] -= K0 * P01;
    kf.P[1][0] -= K1 * P00;
    kf.P[1][1] -= K1 * P01;

    return kf.angle;
}

// ---------------------------------------------------------------------------
// MPU-6050 helpers
// ---------------------------------------------------------------------------
static void mpu_write(uint8_t reg, uint8_t val)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

static void mpu_init()
{
    Wire.begin();
    Wire.setClock(400000);            // 400 kHz fast mode

    mpu_write(REG_PWR_MGMT_1, 0x80); // reset
    delay(100);
    mpu_write(REG_PWR_MGMT_1, 0x01); // wake up, use PLL with X gyro ref
    mpu_write(REG_SMPLRT_DIV, 0x04); // sample rate = 1 kHz / (1+4) = 200 Hz
    mpu_write(REG_CONFIG,     0x03); // DLPF: 44 Hz accel / 42 Hz gyro
    mpu_write(REG_GYRO_CFG,  0x00); // gyro FS: +/-250 dps
    mpu_write(REG_ACCEL_CFG, 0x00); // accel FS: +/-2 g
    delay(10);
}

struct ImuData {
    float ax, ay, az;   // g
    float gx, gy, gz;   // deg/s
};

static ImuData mpu_read()
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_ACCEL_XOUT);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 14, true);

    int16_t raw_ax = (Wire.read() << 8) | Wire.read();
    int16_t raw_ay = (Wire.read() << 8) | Wire.read();
    int16_t raw_az = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read();   // temperature, discard
    int16_t raw_gx = (Wire.read() << 8) | Wire.read();
    int16_t raw_gy = (Wire.read() << 8) | Wire.read();
    int16_t raw_gz = (Wire.read() << 8) | Wire.read();

    ImuData d;
    d.ax = (float)raw_ax / ACCEL_SCALE;
    d.ay = (float)raw_ay / ACCEL_SCALE;
    d.az = (float)raw_az / ACCEL_SCALE;
    d.gx = (float)raw_gx / GYRO_SCALE;
    d.gy = (float)raw_gy / GYRO_SCALE;
    d.gz = (float)raw_gz / GYRO_SCALE;
    return d;
}

// ---------------------------------------------------------------------------
// Servo instances and output helpers
// ---------------------------------------------------------------------------
static Servo servo_pitch;
static Servo servo_roll;

// Map PID output [-1, 1] to servo microseconds [1000, 2000]
static inline int pid_to_us(float u)
{
    int us = SERVO_MID_US + (int)(u * SERVO_RANGE_US);
    if (us < 1000) us = 1000;
    if (us > 2000) us = 2000;
    return us;
}

// ---------------------------------------------------------------------------
// PID controllers
// ---------------------------------------------------------------------------
static PID pid_pitch(PITCH_KP, PITCH_KI, PITCH_KD, -1.0f, 1.0f, SAMPLE_MS);
static PID pid_roll( ROLL_KP,  ROLL_KI,  ROLL_KD,  -1.0f, 1.0f, SAMPLE_MS);

// ---------------------------------------------------------------------------
// Timer2 interrupt flag — set every 5 ms
// ---------------------------------------------------------------------------
volatile bool g_run_control = false;

ISR(TIMER2_COMPA_vect)
{
    g_run_control = true;
}

static void timer2_init_200hz()
{
    // CTC mode, prescaler 1024, compare match at 78 => ~200 Hz on 16 MHz
    TCCR2A = (1 << WGM21);
    TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20);
    OCR2A  = 77;
    TIMSK2 = (1 << OCIE2A);
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------
void setup()
{
    Serial.begin(115200);
    mpu_init();

    servo_pitch.attach(PIN_SERVO_PITCH, 1000, 2000);
    servo_roll.attach(PIN_SERVO_ROLL,   1000, 2000);
    servo_pitch.writeMicroseconds(SERVO_MID_US);
    servo_roll.writeMicroseconds(SERVO_MID_US);

    // Let the Kalman filter converge before accepting commands
    delay(500);

    timer2_init_200hz();

    Serial.println("t_ms,pitch_sp,pitch_est,roll_sp,roll_est,u_pitch,u_roll");
}

// ---------------------------------------------------------------------------
// Main loop — control logic runs only on interrupt flag
// ---------------------------------------------------------------------------
void loop()
{
    if (!g_run_control) return;
    g_run_control = false;

    static uint32_t t_ms = 0;
    t_ms += 5;

    // Read IMU
    ImuData imu = mpu_read();

    // Attitude from accelerometer (small-angle, Z points up when level)
    float accel_pitch_rad = atan2f(-imu.ax, imu.az);
    float accel_roll_rad  = atan2f( imu.ay, imu.az);

    const float DT = SAMPLE_MS / 1000.0f;

    // Kalman filter: gyro rates in deg/s match the update signature
    // (kalman_update expects angle in radians, rate in deg/s — convert inside)
    float gyro_pitch_dps = -imu.gy;  // sign convention: positive nose-up
    float gyro_roll_dps  =  imu.gx;

    float est_pitch_rad = kalman_update(kf_pitch, accel_pitch_rad,
                                        gyro_pitch_dps * (float)(M_PI / 180.0),
                                        DT);
    float est_roll_rad  = kalman_update(kf_roll,  accel_roll_rad,
                                        gyro_roll_dps  * (float)(M_PI / 180.0),
                                        DT);

    float est_pitch_deg = est_pitch_rad * (180.0f / (float)M_PI);
    float est_roll_deg  = est_roll_rad  * (180.0f / (float)M_PI);

    // PID
    float u_pitch = pid_pitch.compute(g_pitch_setpoint, est_pitch_deg);
    float u_roll  = pid_roll.compute( g_roll_setpoint,  est_roll_deg);

    // Servo output
    servo_pitch.writeMicroseconds(pid_to_us(u_pitch));
    servo_roll.writeMicroseconds( pid_to_us(u_roll));

    // Telemetry at 50 Hz (every 4th cycle)
    static uint8_t telem_div = 0;
    if (++telem_div >= 4) {
        telem_div = 0;
        Serial.print(t_ms);         Serial.print(',');
        Serial.print(g_pitch_setpoint, 2); Serial.print(',');
        Serial.print(est_pitch_deg, 2);    Serial.print(',');
        Serial.print(g_roll_setpoint,  2); Serial.print(',');
        Serial.print(est_roll_deg,  2);    Serial.print(',');
        Serial.print(u_pitch, 4);          Serial.print(',');
        Serial.println(u_roll, 4);
    }
}
