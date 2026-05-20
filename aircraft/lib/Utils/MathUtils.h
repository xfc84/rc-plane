#ifndef MATH_UTILS_H
#define MATH_UTILS_H

#include <stdint.h>

namespace mu {

template <typename T>
inline T clamp(T v, T lo, T hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

inline float mapf(float x, float inMin, float inMax, float outMin, float outMax) {
    if (inMax == inMin) return outMin;
    return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

inline float deg2rad(float d) { return d * 0.01745329252f; }
inline float rad2deg(float r) { return r * 57.2957795131f; }

inline float wrap180(float a) {
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

} /* namespace mu */
#endif
