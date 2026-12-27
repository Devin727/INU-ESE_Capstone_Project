#include <Arduino.h>
#include <Wire.h>
#include <VL6180X.h>

namespace {
constexpr int kSda = 21;
constexpr int kScl = 22;
constexpr uint32_t kI2cHz = 100000;
constexpr uint8_t kExpectedModel = 0xB4;
constexpr uint16_t kRangeTimeoutMs = 200;
constexpr uint32_t kSampleIntervalMs = 500;

VL6180X sensor;
bool ready = false;

bool initializeSensor() {
    // Other ToF sensors can also acknowledge 0x29. Check the ID before configuration.
    Wire.beginTransmission(sensor.getAddress());
    if (Wire.endTransmission() != 0) {
        Serial.println("ERR NO_ACK address=0x29 check 3V3/GND/SDA21/SCL22");
        return false;
    }
    const uint8_t model = sensor.readReg(VL6180X::IDENTIFICATION__MODEL_ID);
    if (sensor.last_status != 0 || model != kExpectedModel) {
        Serial.printf("ERR MODEL_ID got=0x%02X expected=0xB4 check module\n", model);
        return false;
    }

    sensor.init();
    sensor.configureDefault(); // 1x scaling for the initial short-range test.
    if (sensor.last_status != 0 || sensor.readReg(VL6180X::SYSTEM__INTERRUPT_CONFIG_GPIO) != 0x24) {
        Serial.println("ERR CONFIG check sensor power and I2C");
        return false;
    }
    Serial.println("READY TOF050C address=0x29 model=0xB4");
    return true;
}

bool measureRange() {
    const uint16_t distanceMm = sensor.readRangeSingleMillimeters();
    if (sensor.timeoutOccurred()) {
        Serial.println("ERR TIMEOUT check I2C and sensor power");
        return false;
    }
    if (sensor.last_status != 0) {
        Serial.println("ERR I2C range read");
        return false;
    }
    const uint8_t status = sensor.readRangeStatus();
    if (sensor.last_status != 0) {
        Serial.println("ERR I2C status read");
        return false;
    }
    // A failed reading is not a distance. Keep it out of the measurement log.
    if (status != VL6180X_ERROR_NONE || distanceMm == 255) {
        Serial.printf("ERR RANGE ToF_mm=NA distance_cm=NA status=%u\n", status);
    } else {
        const double distanceCm = distanceMm / 10.0;
        Serial.printf("OK ToF_mm=%u distance_cm=%.1f status=0\n", distanceMm, distanceCm);
    }
    return true;
}
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("TOF050C single sensor | SDA=21 SCL=22 | I2C 100 kHz");
    while (!Wire.begin(kSda, kScl, kI2cHz)) {
        Serial.println("ERR I2C_INIT check pins");
        delay(2000);
    }
    Wire.setTimeOut(50);
    sensor.setTimeout(kRangeTimeoutMs);
}

void loop() {
    static uint32_t nextSampleMs = millis();
    const uint32_t now = millis();
    if (static_cast<int32_t>(now - nextSampleMs) < 0) {
        delay(1);
        return;
    }
    nextSampleMs = now + kSampleIntervalMs;
    if (!ready) ready = initializeSensor();
    if (ready) ready = measureRange();
}
