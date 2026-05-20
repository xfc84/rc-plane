#include "PID.h"
#include "MathUtils.h"

PID::PID()
: kp_(0), ki_(0), kd_(0),
  out_max_(1.0f), integ_(0),
  prev_meas_(0), prev_err_(0), first_(true) {}

void PID::setGains(float kp, float ki, float kd) {
    kp_ = kp; ki_ = ki; kd_ = kd;
}

void PID::setOutputLimit(float maxAbs) { out_max_ = maxAbs; }

void PID::reset() {
    integ_ = 0; prev_err_ = 0; prev_meas_ = 0; first_ = true;
}

float PID::update(float setpoint, float measurement, float dt) {
    float err = setpoint - measurement;
    float candidate_integ = integ_ + err * dt;
    float d_meas = first_ ? 0.0f : (measurement - prev_meas_) / dt;
    float d_term = -kd_ * d_meas;
    float p_term = kp_ * err;
    float i_term = ki_ * candidate_integ;

    float u_unclamped = p_term + i_term + d_term;
    float u = mu::clamp(u_unclamped, -out_max_, out_max_);

    bool sat_hi = (u_unclamped >  out_max_) && (err > 0);
    bool sat_lo = (u_unclamped < -out_max_) && (err < 0);
    if (!sat_hi && !sat_lo) integ_ = candidate_integ;

    prev_meas_ = measurement;
    prev_err_  = err;
    first_     = false;
    return u;
}
