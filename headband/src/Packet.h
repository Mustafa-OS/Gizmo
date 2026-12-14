// Packet.h this is the 11-byte packet the headband sends the machine over ESP-NOW,
// 50 times a second. main_esp32/head_tilt.py unpacks it: keep the two in step.
//
// Version history:
//   24 Nov 2026  first version
//   25 Nov 2026  the mic moved to the machine: the headband's clap count stays 0
// Claude AI was used to help code this file, using Opus 5.5.
// The prompting strategy was to ask for the smallest packet that still carries the tilt angle that we required.
 
#pragma once
#include <cstdint>

// packed: no padding, so both boards agree on every byte.
struct __attribute__((packed)) HeadPacket {
    uint8_t magic = 'G';     // packets without it are ignored
    uint8_t version = 2;     // 1 was the joystick controller
    uint8_t seq = 0;         // +1 every packet
    uint8_t clapCount = 0;   // always 0 (the red button replaced the clap)
    uint8_t spare = 0;       // was the joystick press count
    int16_t spare16 = -1;    // was the wheel
    int16_t tiltX = 0;       // roll, tenths of a degree, + = head tipped right
    int16_t tiltY = 0;       // pitch, tenths of a degree, + = head tipped forward
};
static_assert(sizeof(HeadPacket) == 11, "packet must stay 11 bytes");
