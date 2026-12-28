#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>

namespace {
constexpr int kSda = 21;
constexpr int kScl = 22;
constexpr uint8_t kAddress = 0x29;
constexpr uint8_t kModelId = 0xEE;
constexpr uint32_t kPeriodMs = 500;

Adafruit_VL53L0X sensor;
bool ready = false;

bool initializeSensor() {
    // The shorter-range TOF050C also uses 0x29. Check the model before writing settings.
    Wire.beginTransmission(kAddress);
    Wire.write(VL53L0X_REG_IDENTIFICATION_MODEL_ID);
    if (Wire.endTransmission() != 0 || Wire.requestFrom(kAddress, size_t{1}) != 1) {
        Serial.println("ERR I2C address=0x29 check 3V3/GND/SDA21/SCL22");
        return false;
    }
    const int model = Wire.read();
    if (model != kModelId) {
        Serial.printf("ERR MODEL_ID got=0x%02X expected=0xEE check TOF200C\n", model);
        return false;
    }
    if (!sensor.begin(kAddress, false, &Wire)) {
        Serial.println("ERR INIT check TOF200C power and wiring");
        return false;
    }
    Serial.println("READY TOF200C VL53L0X address=0x29 model=0xEE");
    return true;
}

bool measureRange() {
    VL53L0X_RangingMeasurementData_t sample{};
    const VL53L0X_Error error = sensor.rangingTest(&sample);
    if (error != VL53L0X_ERROR_NONE) {
        Serial.printf("ERR SENSOR ToF_mm=NA distance_cm=NA error=%d\n", static_cast<int>(error));
        return false;
    }
    if (sample.RangeStatus != 0) {
        Serial.printf("ERR RANGE ToF_mm=NA distance_cm=NA status=%u\n", sample.RangeStatus);
        return true;
    }
    const uint16_t mm = sample.RangeMilliMeter;
    Serial.printf("OK ToF_mm=%u distance_cm=%.1f status=0\n", mm, mm / 10.0);
    return true;
}
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("TOF200C single sensor | SDA=21 SCL=22 | I2C 100 kHz");
    while (!Wire.begin(kSda, kScl, 100000)) {
        Serial.println("ERR I2C_INIT check pins");
        delay(2000);
    }
    Wire.setTimeOut(50);
}

void loop() {
    static uint32_t nextSampleMs = millis();
    const uint32_t now = millis();
    if (static_cast<int32_t>(now - nextSampleMs) < 0) {
        delay(1);
        return;
    }
    nextSampleMs = now + kPeriodMs;
    if (!ready) ready = initializeSensor();
    if (ready) ready = measureRange();
}
