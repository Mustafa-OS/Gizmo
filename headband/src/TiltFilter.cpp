// TiltFilter.cpp - head tilt from the accelerometer and gyro (see TiltFilter.h).
//
// Version history:
//   24 Nov 2026  stubs and hints
//   30 Nov 2026  bodies, for the arm radio test
//
// Claude AI was used to help us code this file, using Opus 5.5. 
// The prompting strategy was to have it write give us hints and explain to us if there was an error.

#include "TiltFilter.h"
#include "HeadbandConfig.h"
#include <cmath>

// Tilt in degrees from the accelerometer alone.
Tilt tiltFromAccel(float ax, float ay, float az) {
    const float toDeg = 180.0f / float(M_PI);
    Tilt t;
    t.pitch = std::atan2(-ax, std::hypot(ay, az)) * toDeg;
    t.roll = std::atan2(ay, az) * toDeg;
    return t;
}

// Blends one reading into the tilt.
void TiltFilter::update(float ax, float ay, float az, float gx, float gy, float dt) {
    const Tilt a = tiltFromAccel(ax, ay, az);
    if (first_) {             // nothing to blend with yet
        t_ = a;
        first_ = false;
        return;
    }
    // The gyro's step on the last tilt, nudged 2% towards the accelerometer
    const float w = hcfg::kTiltGyroWeight;
    t_.pitch = w * (t_.pitch + gy * dt) + (1 - w) * a.pitch;
    t_.roll = w * (t_.roll + gx * dt) + (1 - w) * a.roll;
}
