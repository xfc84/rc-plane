#ifndef PID_H
#define PID_H

class PID {
public:
    PID();
    void  setGains(float kp, float ki, float kd);
    void  setOutputLimit(float maxAbs);
    void  reset();
    float update(float setpoint, float measurement, float dt);
    float lastError() const { return prev_err_; }

private:
    float kp_, ki_, kd_;
    float out_max_;
    float integ_;
    float prev_meas_, prev_err_;
    bool  first_;
};

#endif
