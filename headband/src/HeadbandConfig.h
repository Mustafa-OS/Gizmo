// HeadbandConfig.h - this is the headband's numbers and pins: a XIAO ESP32-S3 and a
// GY-521 (MPU6050) on the forehead, on a USB power bank.
//
// Version history:
//   24 Nov 2026  first version
//   30 Nov 2026  an axis map measured worn, plus a 2 deg mount tilt
//   5 Dec 2026   both replaced by kMount, measured by the calibration
//   9 Dec 2026   moved to the XIAO ESP32-S3: its pins and a new mount block
//
// Claude AI was used to help complete file, using Opus 5.5. 
// The prompting strategy was to ask for all the headband's pins and numbers in one place.

#pragma once

namespace hcfg {

// ---- Tilt (MPU6050)
constexpr float kImuRate        = 100.0f;  // Hz, reading and filtering the MPU6050
constexpr float kTiltGyroWeight = 0.98f;   // filter: 0.98 gyro, 0.02 accelerometer per reading

// ---- How the GY-521 sits: each row is a head axis (forward, left, up) in the
// module's x, y, z. Looking at the board reads 0 roll, 0 pitch (neutral).
// calibrate_headband.py measures it and rewrites the block below.
// BEGIN MOUNT
constexpr float kMount[3][3] = {
    {-0.09715f, -0.02065f,  0.99506f},   // forward
    {-0.14090f,  0.99000f,  0.00679f},   // left
    {-0.98525f, -0.13954f, -0.09909f},   // up
};
constexpr const char* kMountFrom = "calibrated 09 Dec 13:13";
// END MOUNT

// ---- Radio
constexpr unsigned kSendEveryMs = 20;      // 50 packets a second
constexpr int kRadioChannel     = 1;       // ESP-NOW channel; must match the machine

// ---- Pins
constexpr int kPinSda = 5, kPinScl = 6;    // SDA D4 = GPIO5, SCL D5 = GPIO6

}  // namespace hcfg
