// TiltFilter.h - this shows how far the head is tilted - a complementary filter, mostly gyro
// (smooth) with a little accelerometer (stops the drift), in the head frame.
//
// Version history:
//   24 Nov 2026  header, with stubs and hints for the bodies
//   30 Nov 2026  the bodies in TiltFilter.cpp, by Claude (AI), for the arm radio test
//
// Claude AI was used to code this file, using Opus 5.5. 
// The prompting strategy was to explain the output we wanted, and then understood and simplifying the code that was produced..

#pragma once

struct Tilt { float pitch = 0, roll = 0; };   // deg: pitch + = tipped forward, roll + = tipped right

// Tilt in degrees from the accelerometer alone (any units: only gravity's direction counts).
Tilt tiltFromAccel(float ax, float ay, float az);

// Keeps the head's tilt up to date, one reading at a time.
class TiltFilter {
public:
    // Adds one reading. In: accelerometer; gx, gy = roll and pitch rates (deg/s); dt in s.
    void update(float ax, float ay, float az, float gx, float gy, float dt);
    Tilt tilt() const { return t_; }      // the latest tilt (deg)
private:
    Tilt t_;
    bool first_ = true;   // the first reading is taken as it is
};
