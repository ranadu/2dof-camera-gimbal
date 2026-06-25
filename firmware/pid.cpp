#include "pid.h"
#include <math.h>

PID::PID(float kp, float ki, float kd,
         float outMin, float outMax, float sampleTimeMs)
    : _kp(kp), _ki(ki), _kd(kd),
      _outMin(outMin), _outMax(outMax),
      _dt(sampleTimeMs / 1000.0f),
      _integral(0.0f), _prevMeas(0.0f), _firstRun(true)
{}

/*
 * Derivative-on-measurement: the d-term acts on d(measurement)/dt, not d(error)/dt.
 * This prevents the derivative kick when the setpoint steps.
 * Integral clamping: the integral is clamped so it alone cannot saturate the output,
 * which is simpler and safer than back-calculation for this application.
 */
float PID::compute(float setpoint, float measurement)
{
    float err = setpoint - measurement;

    if (_firstRun) {
        _prevMeas = measurement;
        _firstRun = false;
    }

    float dMeas = (measurement - _prevMeas) / _dt;
    _prevMeas = measurement;

    _integral += err * _dt;

    // Clamp integral so its contribution alone stays within output limits
    float iMax = (_ki > 1e-9f) ? _outMax / _ki : 0.0f;
    if (_integral >  iMax) _integral =  iMax;
    if (_integral < -iMax) _integral = -iMax;

    float out = _kp * err - _kd * dMeas + _ki * _integral;
    if (out > _outMax) out = _outMax;
    if (out < _outMin) out = _outMin;
    return out;
}

void PID::reset()
{
    _integral = 0.0f;
    _firstRun = true;
}

void PID::setGains(float kp, float ki, float kd)
{
    _kp = kp;
    _ki = ki;
    _kd = kd;
}
