// TOF050C(VL6180X) 3개 동시 시험 (ESP32 DevKitC / ESP32-S3 DevKitC-1).
// 세 센서의 초기 주소가 모두 0x29 라서, SHUT 핀으로 하나씩 켜면서 0x30, 0x31, 0x32 로 바꾼다.
// 바꾼 주소는 센서 전원이나 SHUT 이 꺼지면 0x29 로 돌아가므로 켤 때마다 다시 정한다.
#include <Arduino.h>
#include <VL6180X.h>
#include <Wire.h>

namespace {
#if CONFIG_IDF_TARGET_ESP32S3
constexpr int kSda = 8, kScl = 9;
constexpr int kShut[3] = {4, 5, 6};
#else
constexpr int kSda = 21, kScl = 22;
constexpr int kShut[3] = {13, 16, 17};
#endif
constexpr uint32_t kI2cHz = 100000;
constexpr uint8_t kDefaultAddress = 0x29;
constexpr uint8_t kAddress[3] = {0x30, 0x31, 0x32};
constexpr uint8_t kModelId = 0xB4;
constexpr uint16_t kRangeTimeoutMs = 200;
constexpr uint32_t kPeriodMs = 200;
constexpr uint32_t kRetryMs = 2000;
constexpr uint32_t kSummaryMs = 10000;

struct Channel {
    VL6180X dev;
    bool ready = false;
    uint32_t ok = 0, rangeError = 0, lost = 0, sum = 0;
    uint16_t low = 0, high = 0;
};
Channel ch[3];

bool answers(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

void turnOff(int i) {
    pinMode(kShut[i], OUTPUT);
    digitalWrite(kShut[i], LOW);
    ch[i].ready = false;
}

// 3.3 V 를 직접 내보내지 않고 핀을 놓아 모듈의 풀업으로 켜지게 한다.
void turnOn(int i) { pinMode(kShut[i], INPUT_PULLUP); }

bool fail(int i, const char* reason) {
    Serial.printf("ERR S%d %s\n", i + 1, reason);
    turnOff(i);
    return false;
}

bool start(int i) {
    turnOff(i);
    delay(10);
    // 준비되지 않은 센서는 모두 꺼져 있어야 한다. 이때 0x29 가 응답하면 꺼지지 않은 센서가 있는 것이다.
    if (answers(kDefaultAddress)) return fail(i, "SHUT_NOT_WORKING 0x29 가 꺼지지 않음. SHUT 배선 3개 확인");
    turnOn(i);
    delay(10);
    if (!answers(kDefaultAddress)) return fail(i, "NO_ACK 전원, GND, SDA, SCL, SHUT 배선 확인");

    VL6180X& dev = ch[i].dev;
    dev = VL6180X();                              // 라이브러리가 기억하는 주소도 0x29 로 되돌린다
    dev.setTimeout(kRangeTimeoutMs);
    const uint8_t model = dev.readReg(VL6180X::IDENTIFICATION__MODEL_ID);
    if (dev.last_status != 0 || model != kModelId) return fail(i, "MODEL_ID TOF050C 가 아님 (TOF200C 와 섞였는지 확인)");
    dev.init();
    dev.configureDefault();
    dev.setAddress(kAddress[i]);
    if (!answers(kAddress[i]) || answers(kDefaultAddress)) return fail(i, "ADDRESS 주소 변경 실패");
    if (dev.readReg(VL6180X::IDENTIFICATION__MODEL_ID) != kModelId || dev.last_status != 0) return fail(i, "ADDRESS 새 주소에서 읽기 실패");
    ch[i].ready = true;
    Serial.printf("READY S%d address=0x%02X SHUT=GPIO%d\n", i + 1, kAddress[i], kShut[i]);
    return true;
}

// 오류값을 거리로 쓰지 않는다.
void measure(int i, char* text, size_t size) {
    Channel& c = ch[i];
    if (!c.ready) { snprintf(text, size, "없음"); return; }
    const uint16_t mm = c.dev.readRangeSingleMillimeters();
    const bool broken = c.dev.timeoutOccurred() || c.dev.last_status != 0;
    const uint8_t status = broken ? 0 : c.dev.readRangeStatus();
    if (broken || c.dev.last_status != 0) {
        ++c.lost;
        turnOff(i);
        snprintf(text, size, "끊김");
        return;
    }
    if (status != VL6180X_ERROR_NONE || mm == 255) {
        ++c.rangeError;
        snprintf(text, size, "범위밖(%u)", status);
        return;
    }
    c.low = c.ok == 0 ? mm : min(c.low, mm);
    c.high = c.ok == 0 ? mm : max(c.high, mm);
    ++c.ok;
    c.sum += mm;
    snprintf(text, size, "%u mm", mm);
}

void clearStats() {
    for (Channel& c : ch) c.ok = c.rangeError = c.lost = c.sum = c.low = c.high = 0;
}

void summary() {
    Serial.println("---- 최근 10초 ----");
    for (int i = 0; i < 3; ++i) {
        const Channel& c = ch[i];
        if (c.ok) Serial.printf("S%d 정상 %lu, 범위밖 %lu, 끊김 %lu | 평균 %.1f, 최소 %u, 최대 %u mm\n", i + 1, (unsigned long)c.ok, (unsigned long)c.rangeError, (unsigned long)c.lost, (double)c.sum / c.ok, c.low, c.high);
        else Serial.printf("S%d 정상 0, 범위밖 %lu, 끊김 %lu\n", i + 1, (unsigned long)c.rangeError, (unsigned long)c.lost);
    }
    Serial.println("-------------------");
    clearStats();
}
}  // namespace

void setup() {
    for (int i = 0; i < 3; ++i) turnOff(i);
    Serial.begin(115200);
    delay(1000);
    Serial.printf("TOF050C x3 | SDA=%d SCL=%d SHUT=%d,%d,%d\n", kSda, kScl, kShut[0], kShut[1], kShut[2]);
    while (!Wire.begin(kSda, kScl, kI2cHz)) {
        Serial.println("ERR I2C_INIT 핀 확인");
        delay(2000);
    }
    Wire.setTimeOut(50);
    for (int i = 0; i < 3; ++i) start(i);
}

void loop() {
    static uint32_t lastSample = 0, lastRetry = millis(), lastSummary = millis();
    const uint32_t now = millis();
    if (now - lastRetry >= kRetryMs) {
        lastRetry = now;
        for (int i = 0; i < 3; ++i) if (!ch[i].ready) start(i);
    }
    if (now - lastSample < kPeriodMs) { delay(1); return; }
    lastSample = now;
    char text[3][24];
    for (int i = 0; i < 3; ++i) measure(i, text[i], sizeof text[i]);   // 차례로 재서 서로의 빛이 섞이지 않게 한다
    Serial.printf("S1 %s | S2 %s | S3 %s\n", text[0], text[1], text[2]);
    if (now - lastSummary >= kSummaryMs) { lastSummary = now; summary(); }
}
