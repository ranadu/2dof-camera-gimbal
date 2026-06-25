#pragma once

class PID {
public:
    PID(float kp, float ki, float kd,
        float outMin, float outMax, float sampleTimeMs);

    float compute(float setpoint, float measurement);
    void  reset();
    void  setGains(float kp, float ki, float kd);

private:
    float _kp, _ki, _kd;
    float _outMin, _outMax;
    float _dt;           // seconds
    float _integral;
    float _prevMeas;
    bool  _firstRun;
};
