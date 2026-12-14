// HeadFrame.h  turns one MPU6050 reading from the module's own axes into the
// head frame (x forward, y left, z up), using kMount from HeadbandConfig.h.
//
// Version history:
//   25 Nov 2026  first version: the GY-521's axes and a mount tilt turned in code
//   5 Dec 2026   one measured rotation, kMount, instead
//
// Claude AI was used to code this file, using Opus 5.5. 
// The prompting strategy was to explain how the sensor sits on the head and ask for the maths behind it.

#pragma once
#include "HeadbandConfig.h"

// Compile-time helpers for the kMount checks below.
namespace headframe {
constexpr float dot(int i, int j) {          // row i of kMount . row j
    return hcfg::kMount[i][0] * hcfg::kMount[j][0] + hcfg::kMount[i][1] * hcfg::kMount[j][1] +
           hcfg::kMount[i][2] * hcfg::kMount[j][2];
}
constexpr bool near(float a, float b) { return a - b < 0.01f && b - a < 0.01f; }
constexpr float crossDotUp() {               // (forward x left) . up: +1 if right-handed
    return (hcfg::kMount[0][1] * hcfg::kMount[1][2] - hcfg::kMount[0][2] * hcfg::kMount[1][1]) * hcfg::kMount[2][0] +
           (hcfg::kMount[0][2] * hcfg::kMount[1][0] - hcfg::kMount[0][0] * hcfg::kMount[1][2]) * hcfg::kMount[2][1] +
           (hcfg::kMount[0][0] * hcfg::kMount[1][1] - hcfg::kMount[0][1] * hcfg::kMount[1][0]) * hcfg::kMount[2][2];
}
}  // namespace headframe

// kMount must be a proper rotation, or it won't compile.
static_assert(headframe::near(headframe::dot(0, 0), 1) && headframe::near(headframe::dot(1, 1), 1) &&
              headframe::near(headframe::dot(2, 2), 1),
              "HeadbandConfig.h: each kMount row must be one unit long (calibrate again)");
static_assert(headframe::near(headframe::dot(0, 1), 0) && headframe::near(headframe::dot(0, 2), 0) &&
              headframe::near(headframe::dot(1, 2), 0),
              "HeadbandConfig.h: the kMount rows must be at right angles (calibrate again)");
static_assert(headframe::near(headframe::crossDotUp(), 1),
              "HeadbandConfig.h: kMount must be right-handed, forward x left = up (calibrate again)");

// Turns one accelerometer or gyro reading into the head frame (forward, left, up).
inline void toHeadFrame(const float module[3], float head[3]) {
    for (int i = 0; i < 3; i++)
        head[i] = hcfg::kMount[i][0] * module[0] + hcfg::kMount[i][1] * module[1] +
                  hcfg::kMount[i][2] * module[2];
}
