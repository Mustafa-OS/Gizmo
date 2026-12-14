// headband.ino - the headband we are using is an ESP32-S3 with a GY-521 (MPU6050), on a
// USB power bank. It reads how far the head is tilted and sends it to the machine
// 50 times a second.
//
// The board is a Seeed XIAO ESP32-S3 (--fqbn esp32:esp32:XIAO_ESP32S3:USBMode=hwcdc), boards
// package "esp32" 3.x/4.x by Espressif. Serial Monitor at 115200 over the USB-C
// port ("USB CDC On Boot" enabled) shows the tilt.
//
// Design:
//   - ESP-NOW broadcast: the ESP32's own radio.
//   - One job: loop() at 100 Hz reads the MPU6050, turns the reading into the head
//     frame (src/HeadFrame.h), filters it and sends every second reading. One task
//     is enough, so it runs on a single core.
//   - No clap - previously we thought about using clap, but the red button on the machine replaced it on 3 Dec.
//
// Version history:
//   24 Nov 2026  first version
//   25 Nov 2026  moved to the XIAO for the first time
//   9 Dec 2026   moved to the XIAO ESP32-S3 for the demo

// Claude AI was used to code this file, using Opus 5.5. 
// The prompting strategy was to explain the tilt-to-steer idea in depth, and then build it up one feature at a time.
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "src/HeadFrame.h"
#include "src/HeadbandConfig.h"
#include "src/Packet.h"
#include "src/TiltFilter.h"

// ---- Settings
constexpr uint8_t kMpu = 0x68;              // MPU6050 address (AD0 to GND)
constexpr float kAccelPerG = 16384.0f;      // +-2 g range
constexpr float kGyroPerDps = 65.5f;        // +-500 deg/s range
constexpr int kBiasSamples = 100;           // gyro readings per start-up window (1 s)
constexpr int kBiasTries = 5;               // windows at most; the stillest is kept
constexpr float kStillSpread = 1.0f;        // deg/s: a window varying less than this is still
constexpr bool kDebugPrint = true;          // print the tilt 5 times a second
constexpr int kLostAfter = 5;               // failed reads in a row (50 ms) before the sensor counts as lost
constexpr uint32_t kRetryMs = 250;          // ms between tries at waking a lost MPU6050
// Also print each sent reading over USB as "D,ms,ax,ay,az,temp,gx,gy,gz"
// for calibrate_headband.py: raw units, head frame (x forward, y left, z up),
// gyro bias taken off.

constexpr bool kRawLines = true;
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};   // ESP-NOW: to everyone

// ---- State
TiltFilter gFilter;
HeadPacket gPacket;
float gGyroBias[3] = {0, 0, 0};             // deg/s, on the module's own axes

// Stops for good, printing why once a second.
// In: why, the message.  Out: never returns.
void failForever(const char* why) {
    while (true) {
        Serial.printf("# %s\n", why);
        delay(1000);
    }
}

// ---- The MPU6050 over I2C

// The last I2C result, for the "# ... not found" messages: Wire's codes
// (0 fine, 2 no answer, 4 other error, 5 timed out), or ours: 6 a short
// reading, 7 all zeros (the sensor asleep). On the esp32 4.x core a sensor
// that doesn't answer a write gives 4, not 2.
int gI2cError = 0;
bool gWireStarted = false, gSdaWasLow = false, gSclLow = false;

// Puts a gI2cError code into words.
// In: e, the code.  Out: a few words for it.
const char* i2cWhy(int e) {
    switch (e) {
        case 0: return "answered";
        case 2:
        case 4: return "no answer";
        case 5: return "timed out";
        case 6: return "short reading";
        case 7: return "reads all zero, asleep";
        default: return "I2C error";
    }
}

// Writes one MPU6050 register.
// In: reg, value.  Out: true if it answered (the code goes in gI2cError).
bool writeMpu(uint8_t reg, uint8_t value) {
    if (!gWireStarted) { gI2cError = 4; return false; }   // bus off: see reportSensor()
    Wire.beginTransmission(kMpu);
    Wire.write(reg);
    Wire.write(value);
    gI2cError = Wire.endTransmission();
    return gI2cError == 0;
}

// With the I2C bus off: does this wire reach the sensor board? The GY-521's
// pull-ups (a few kilohms) beat the XIAO's weak pull-down (about 45 kilohms)
// when the wire is whole:
//   high with pull-up and with pull-down: connected
//   high with pull-up, low with pull-down: open (a broken wire or joint)
//   low both ways: held low (shorted to GND, or the sensor stuck)
// In: pin, SDA or SCL.  Out: the wire's state as text.
const char* wireState(int pin) {
    pinMode(pin, INPUT_PULLUP);
    delayMicroseconds(50);
    bool up = digitalRead(pin) == HIGH;
    pinMode(pin, INPUT_PULLDOWN);
    delayMicroseconds(50);
    bool down = digitalRead(pin) == HIGH;
    pinMode(pin, INPUT);
    if (up && down) return "connected";
    if (up) return "OPEN, not reaching the sensor";
    if (!down) return "held low";
    return "odd";
}

// Prints one line saying why the MPU6050 isn't answering, then "(trying again)".
// Turns the I2C bus off: the next mpuStart() turns it on again.
// In: what, the start of the line.
void reportSensor(const char* what) {
    bool at69 = false;
    if (gWireStarted) {                       // with AD0 high it answers at 0x69 instead
        Wire.beginTransmission(kMpu + 1);
        at69 = Wire.endTransmission() == 0;
    }
    Wire.end();
    const char* sda = wireState(hcfg::kPinSda);
    const char* scl = wireState(hcfg::kPinScl);
    Serial.printf("# %s (%s, I2C error %d; SDA wire %s, SCL wire %s%s%s): check SDA D4, SCL D5, 3V3, GND (trying again)\n",
                  what, i2cWhy(gI2cError), gI2cError, sda, scl, gWireStarted ? "" : "; Wire didn't start",
                  at69 ? "; something answers at 0x69" : "");
    // Using Wire while it's off would leave the Wire library holding its lock,
    // and the next Wire.end() would wait for ever (esp32 core 4.0.0), so
    // writeMpu() and readMpu() check this first.
    gWireStarted = false;
}

// Frees the I2C bus. The MPU6050 keeps its power while the XIAO restarts
// (opening the USB port restarts it), so a restart mid-reading can leave it
// holding SDA low, waiting for clock pulses that never come. Up to 9 pulses
// on SCL let it finish its byte, then a STOP resets it. Done with Wire off.
// Out: sets gSclLow (SCL stuck low) and gSdaWasLow (SDA was held low).
void clearBus() {
    const int sda = hcfg::kPinSda, scl = hcfg::kPinScl;
    pinMode(sda, INPUT_PULLUP);
    pinMode(scl, OUTPUT_OPEN_DRAIN);
    digitalWrite(scl, HIGH);
    delayMicroseconds(10);
    gSclLow = digitalRead(scl) == LOW;        // released but still low: something holds it
    gSdaWasLow = digitalRead(sda) == LOW;
    for (int i = 0; i < 9 && digitalRead(sda) == LOW; i++) {
        digitalWrite(scl, LOW);
        delayMicroseconds(10);
        digitalWrite(scl, HIGH);
        delayMicroseconds(10);
    }
    pinMode(sda, OUTPUT_OPEN_DRAIN);          // START then STOP: SDA falls, then rises, with SCL high
    digitalWrite(sda, LOW);
    delayMicroseconds(10);
    digitalWrite(sda, HIGH);
    delayMicroseconds(10);
    pinMode(sda, INPUT);
    pinMode(scl, INPUT);
}

// Frees the bus, wakes the MPU6050 and sets its filter and ranges.
// Out: false if it doesn't answer.
bool mpuStart() {
    static bool wireOn = false;
    if (wireOn) Wire.end();
    clearBus();
    gWireStarted = Wire.begin(hcfg::kPinSda, hcfg::kPinScl);
    Wire.setClock(400000);
    wireOn = true;
    return writeMpu(0x6B, 0x00) &&            // wake up
           writeMpu(0x1A, 0x03) &&            // 44 Hz low-pass
           writeMpu(0x1B, 0x08) &&            // gyro +-500 deg/s
           writeMpu(0x1C, 0x00);              // accelerometer +-2 g
}

// Reads the MPU6050 on the module's own axes.
// In: accel and gyro to fill; tempRaw, if the raw temperature is wanted.
// Out: accel in g, gyro in deg/s. False if the read failed, or if the
// accelerometer reads exactly 0 0 0: gravity never does, but a sensor that
// lost power for a moment wakes up asleep, reading all zeros.
bool readMpu(float accel[3], float gyro[3], int16_t* tempRaw = nullptr) {
    if (!gWireStarted) { gI2cError = 4; return false; }   // bus off: see reportSensor()
    Wire.beginTransmission(kMpu);
    Wire.write(0x3B);                                   // ACCEL_XOUT_H: 14 bytes from here
    gI2cError = Wire.endTransmission(false);            // false: keep the bus for the read
    if (gI2cError != 0) return false;
    if (Wire.requestFrom(kMpu, (uint8_t)14) != 14) { gI2cError = 6; return false; }
    int16_t raw[7];                                     // ax ay az temperature gx gy gz
    for (int i = 0; i < 7; i++) {
        uint8_t high = Wire.read(), low = Wire.read();  // big-endian
        raw[i] = int16_t((high << 8) | low);
    }
    if (raw[0] == 0 && raw[1] == 0 && raw[2] == 0) { gI2cError = 7; return false; }
    for (int i = 0; i < 3; i++) {
        accel[i] = raw[i] / kAccelPerG;
        gyro[i] = raw[4 + i] / kGyroPerDps;
    }
    if (tempRaw) *tempRaw = raw[3];
    return true;
}

// ---- Start-up

// Measures the gyro bias: its reading when nothing turns. There's no LED to say
// "hold still", so it measures 1 s windows until one is still (up to kBiasTries)
// and keeps the stillest. A headband moved as it starts still gets a fair bias;
// the filter's accelerometer share mops up what's left.
// Out: gGyroBias, in deg/s; false if the MPU6050 never answered.
bool measureGyroBias() {
    float bestSpread = -1;
    for (int t = 0; t < kBiasTries; t++) {
        float sum[3] = {0, 0, 0}, lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
        int good = 0;
        for (int i = 0; i < kBiasSamples; i++) {
            float accel[3], gyro[3];
            if (readMpu(accel, gyro)) {
                for (int k = 0; k < 3; k++) {
                    sum[k] += gyro[k];
                    lo[k] = fminf(lo[k], gyro[k]);
                    hi[k] = fmaxf(hi[k], gyro[k]);
                }
                good++;
            }
            delay(10);
        }
        if (good < kBiasSamples / 2) continue;          // mostly failed reads: try again
        float spread = fmaxf(hi[0] - lo[0], fmaxf(hi[1] - lo[1], hi[2] - lo[2]));
        if (bestSpread < 0 || spread < bestSpread) {
            bestSpread = spread;
            for (int k = 0; k < 3; k++) gGyroBias[k] = sum[k] / good;
        }
        Serial.printf("# gyro window %d: varies by %.2f deg/s%s\n", t + 1, spread,
                      spread < kStillSpread ? ", still" : ": moving, keep it still");
        if (spread < kStillSpread) break;
    }
    return bestSpread >= 0;
}

// Keeps trying until the MPU6050 answers and the gyro bias is measured.
// Out: returns only once both are done.
void startSensor() {
    for (int tries = 0;; tries++) {
        if (mpuStart()) {
            if (gSdaWasLow) Serial.println("# the MPU6050 was holding SDA low after the restart: freed it");
            delay(100);
            Serial.println("# keep the headband still...");
            if (measureGyroBias()) return;
            reportSensor("MPU6050 stopped answering");
        } else if (tries % 4 == 0) {          // say so once a second
            reportSensor("MPU6050 not found");
        }
        delay(250);
    }
}

// Starts Serial, the MPU6050 and ESP-NOW.
// Out: prints "# headband ready: ..." with the mount it runs; the calibration
// waits for that line.
void setup() {
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxTimeoutMs(0);   // USB serial: never wait for a laptop that isn't listening
#endif

    // MPU6050: wake it, then measure the gyro bias
    startSensor();

    // Radio: ESP-NOW broadcast, not joining any network
    WiFi.mode(WIFI_STA);                      // radio on, no network
    esp_wifi_set_channel(hcfg::kRadioChannel, WIFI_SECOND_CHAN_NONE);
    if (esp_now_init() != ESP_OK) failForever("ESP-NOW didn't start");
    // Send to everyone (broadcast): no router, no pairing
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, kBroadcast, 6);
    peer.channel = hcfg::kRadioChannel;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) failForever("couldn't add the broadcast peer");

    // The calibration waits for this line
    Serial.printf("# headband ready: gyro bias %.2f %.2f %.2f deg/s; channel %d; mount: %s",
                  gGyroBias[0], gGyroBias[1], gGyroBias[2], hcfg::kRadioChannel, hcfg::kMountFrom);
    Serial.println();
}

// ---- Main loop

// Runs 100 times a second: reads the MPU6050 and updates the tilt.
// Out: every second reading is sent to the machine (50 a second).
void loop() {
    // Time the readings at kImuRate (100 Hz)
    const uint32_t period = uint32_t(1e6f / hcfg::kImuRate);
    static uint32_t next = micros(), last = micros();
    uint32_t now = micros();
    if (int32_t(now - next) < 0) return;      // not time yet
    // Next reading one period on; more than 5 periods behind: count from now
    next = (int32_t(now - next) > int32_t(5 * period)) ? now + period : next + period;
    // dt: seconds since the last reading, for the gyro
    float dt = (now - last) / 1e6f;
    last = now;

    // Read it; while the sensor is lost, nothing is sent, so the machine holds still
    float accel[3], gyro[3];
    int16_t tempRaw = 0;
    static int failed = 0;                    // failed reads in a row
    static uint32_t lostAt = 0, lastTry = 0;
    if (!readMpu(accel, gyro, &tempRaw)) {
        if (++failed == kLostAfter) {
            lostAt = millis();
            gSdaWasLow = gSclLow = false;     // those were about the last start
            reportSensor("lost the MPU6050");
        }
        if (failed >= kLostAfter && millis() - lastTry >= kRetryMs) {
            lastTry = millis();
            mpuStart();
        }
        return;
    }
    if (failed >= kLostAfter)
        Serial.printf("# MPU6050 back after %.1f s\n", (millis() - lostAt) / 1000.0f);
    failed = 0;
    // Take off the gyro bias, turn into the head frame and filter
    for (int k = 0; k < 3; k++) gyro[k] -= gGyroBias[k];
    float a[3], g[3];                         // head frame: x forward, y left, z up
    toHeadFrame(accel, a);
    toHeadFrame(gyro, g);
    gFilter.update(a[0], a[1], a[2], g[0], g[1], dt);
    Tilt tilt = gFilter.tilt();

    // Every second reading (50 a second): send it
    static int tick = 0;
    const int ticksPerSend = int(hcfg::kSendEveryMs * hcfg::kImuRate / 1000);
    if (++tick % ticksPerSend != 0) return;
    gPacket.seq++;
    gPacket.tiltX = int16_t(constrain(lroundf(tilt.roll * 10), -1800, 1800));
    gPacket.tiltY = int16_t(constrain(lroundf(tilt.pitch * 10), -1800, 1800));
    esp_now_send(kBroadcast, (const uint8_t*)&gPacket, sizeof gPacket);
    if (kRawLines)
        Serial.printf("D,%lu,%ld,%ld,%ld,%d,%ld,%ld,%ld\n", (unsigned long)millis(),
                      lroundf(a[0] * kAccelPerG), lroundf(a[1] * kAccelPerG), lroundf(a[2] * kAccelPerG),
                      tempRaw, lroundf(g[0] * kGyroPerDps), lroundf(g[1] * kGyroPerDps),
                      lroundf(g[2] * kGyroPerDps));

    if (kDebugPrint && gPacket.seq % 10 == 0) {          // 5 times a second
        Serial.printf("# roll %6.1f pitch %6.1f", tilt.roll, tilt.pitch);
        Serial.println();
    }
}
