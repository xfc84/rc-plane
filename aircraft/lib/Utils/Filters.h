#ifndef FILTERS_H
#define FILTERS_H

namespace flt {

class LPF {
public:
    explicit LPF(float alpha = 0.1f, float init = 0.0f) : a_(alpha), y_(init) {}
    inline float update(float x) { y_ = (1.0f - a_) * y_ + a_ * x; return y_; }
    inline float value() const   { return y_; }
    inline void  reset(float v)  { y_ = v; }
    inline void  setAlpha(float a){ a_ = a; }
private:
    float a_, y_;
};

class Complementary {
public:
    explicit Complementary(float alpha = 0.98f) : a_(alpha), angle_(0.0f) {}
    inline float update(float gyroRate, float accelAngle, float dt) {
        angle_ = a_ * (angle_ + gyroRate * dt) + (1.0f - a_) * accelAngle;
        return angle_;
    }
    inline float angle() const  { return angle_; }
    inline void  reset(float v) { angle_ = v; }
private:
    float a_, angle_;
};

} /* namespace flt */
#endif
