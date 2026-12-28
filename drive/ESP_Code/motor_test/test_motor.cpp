#include <Arduino.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "controller.h"
#include "encoder.h"
#include "esp32_hardware.h"
#include "motor.h"

namespace {
constexpr int kMotorCount = 2;
constexpr int kDefaultPwm = 20;
constexpr int kDefaultDutyLimit = 100;
constexpr double kMaxDurationSeconds = 30.0;
constexpr uint32_t kEncoderReportIntervalMs = 500;

struct MotorRun {
    bool running = false;
    uint32_t startedMs = 0;
    uint32_t durationMs = 0;
};

bool hardwareReady = false;
MotorRun motorRuns[kMotorCount];
bool encoderMonitorEnabled = true;
uint32_t lastEncoderReportMs = 0;
int64_t lastEncoderCounts[kMotorCount] = {};
char line[64];
size_t lineLength = 0;
bool lineOverflow = false;

void printHelp() {
    Serial.println("Enter: [M1|M2] <pwm_pct> <seconds> <duty_limit_pct> (default M1)");
    Serial.println("Defaults: pwm=0 uses 20%; duty_limit=0 uses 100%.");
    Serial.println("Seconds: 0.001 to 30. Negative PWM reverses direction.");
    Serial.println("Duty limit caps PWM. Shaft torque is not measured.");
    Serial.println("Commands: STOP or S (both motors), STATUS, ENC ON, ENC OFF, HELP");
    Serial.println("Invalid commands stop both motors.");
}

void resetEncoderReport(uint32_t now) {
    for (int id = 0; id < kMotorCount; ++id) lastEncoderCounts[id] = getEncoderState(id)->count;
    lastEncoderReportMs = now;
}

void reportEncoders(uint32_t now) {
    const uint32_t elapsedMs = now - lastEncoderReportMs;
    if (!encoderMonitorEnabled || !hardwareReady || elapsedMs < kEncoderReportIntervalMs) return;

    for (int id = 0; id < kMotorCount; ++id) {
        const EncoderState* encoder = getEncoderState(id);
        if (!encoder->hasCount) continue;
        const int64_t delta = encoder->count - lastEncoderCounts[id];
        const double countsPerSecond = static_cast<double>(delta) * 1000.0 / elapsedMs;
        Serial.printf("ENC motor=%d count=%lld delta=%+lld counts_s=%+.1f\n", id + 1,
                      static_cast<long long>(encoder->count), static_cast<long long>(delta),
                      countsPerSecond);
        lastEncoderCounts[id] = encoder->count;
    }
    lastEncoderReportMs = now;
}

void stopTest(uint32_t now, const char* reply = "OK STOP") {
    for (MotorRun& run : motorRuns) run.running = false;
    stopRobot(StopMode::Coast, now);
    if (!hardwareReady || !applyHardwareOutputs(now)) {
        hardwareReady = false;
        Serial.println("ERR HARDWARE");
        return;
    }
    Serial.println(reply);
}

bool readPercent(const char* token, int minimum, int& value) {
    if (token == nullptr) return false;
    char* end = nullptr;
    const long parsed = std::strtol(token, &end, 10);
    if (end == token || *end != '\0' || parsed < minimum || parsed > 100) return false;
    value = static_cast<int>(parsed);
    return true;
}

bool readDuration(const char* token, uint32_t& milliseconds) {
    if (token == nullptr) return false;
    char* end = nullptr;
    const double seconds = std::strtod(token, &end);
    if (end == token || *end != '\0' || !std::isfinite(seconds) ||
        seconds < 0.001 || seconds > kMaxDurationSeconds) return false;
    milliseconds = static_cast<uint32_t>(std::lround(seconds * 1000.0));
    return true;
}

void handleLine(uint32_t now) {
    char* first = std::strtok(line, " \t");
    if (first == nullptr) return;
    for (char* p = first; *p; ++p) {
        *p = static_cast<char>(std::toupper(static_cast<unsigned char>(*p)));
    }
    if (std::strcmp(first, "STOP") == 0 || std::strcmp(first, "S") == 0) {
        stopTest(now);
        return;
    }
    const char* second = std::strtok(nullptr, " \t");
    if (second == nullptr && std::strcmp(first, "STATUS") == 0) {
        for (int id = 0; id < kMotorCount; ++id) {
            const MotorState* motor = getMotorState(id);
            Serial.printf("STATUS motor=%d ready=%d running=%d target=%d applied=%.1f fault=%u\n",
                          id + 1, hardwareReady, motorRuns[id].running, motor->targetPowerPercent,
                          motor->appliedPercent, motor->fault);
        }
        for (int id = 0; id < kMotorCount; ++id) {
            const EncoderState* encoder = getEncoderState(id);
            if (encoder->hasCount) Serial.printf("ENC motor=%d count=%lld\n", id + 1,
                                                 static_cast<long long>(encoder->count));
        }
        return;
    }
    if (second == nullptr && std::strcmp(first, "HELP") == 0) {
        printHelp();
        return;
    }

    const char* third = std::strtok(nullptr, " \t");
    if (std::strcmp(first, "ENC") == 0) {
        if (second == nullptr || third != nullptr ||
            (std::strcmp(second, "ON") != 0 && std::strcmp(second, "OFF") != 0)) {
            stopTest(now, "ERR enter ENC ON or ENC OFF");
            return;
        }
        encoderMonitorEnabled = std::strcmp(second, "ON") == 0;
        resetEncoderReport(now);
        Serial.println(encoderMonitorEnabled ? "OK ENC ON" : "OK ENC OFF");
        return;
    }

    int motorId = 0;
    const char* pwmToken = first;
    if (std::strcmp(first, "M1") == 0 || std::strcmp(first, "M2") == 0) {
        motorId = first[1] - '1';
        pwmToken = second;
        second = third;
        third = std::strtok(nullptr, " \t");
    }

    int pwm = 0;
    int limit = 0;
    uint32_t requestedDuration = 0;
    if (std::strtok(nullptr, " \t") != nullptr || !readPercent(pwmToken, -100, pwm) ||
        !readDuration(second, requestedDuration) || !readPercent(third, 0, limit)) {
        stopTest(now, "ERR enter PWM(-100..100), seconds(0.001..30), duty limit(0..100)");
        return;
    }
    if (pwm == 0) pwm = kDefaultPwm;
    if (limit == 0) limit = kDefaultDutyLimit;
    const int target = std::clamp(pwm, -limit, limit);
    if (!hardwareReady || !setMotorPower(motorId, target)) {
        stopTest(now, "ERR HARDWARE");
        return;
    }

    // Each channel has its own deadline even if the other channel keeps receiving commands.
    motorRuns[motorId] = {true, now, requestedDuration};
    Serial.printf("OK RUN motor=%d requested_pwm=%d target_pwm=%d duration_ms=%lu duty_limit=%d\n",
                  motorId + 1, pwm, target, static_cast<unsigned long>(requestedDuration), limit);
}

void readSerial() {
    for (unsigned remaining = sizeof(line); remaining > 0 && Serial.available() > 0; --remaining) {
        const char byte = static_cast<char>(Serial.read());
        if (byte == '\n' || byte == '\r') {
            if (!lineOverflow && lineLength != 0) {
                line[lineLength] = '\0';
                handleLine(millis());
            }
            lineLength = 0;
            lineOverflow = false;
        } else if (!lineOverflow) {
            if (lineLength < sizeof(line) - 1 && byte != '\0') line[lineLength++] = byte;
            else {
                lineOverflow = true;
                stopTest(millis(), "ERR command too long or invalid");
            }
        }
    }
}
}

void setup() {
    Serial.begin(115200);
    RobotConfig config;
    config.motorCount = kMotorCount;
    for (int id = 0; id < kMotorCount; ++id) config.motors[id].outputLimitPercent = 100;

    BoardSettings board;
    board.hardwareEnabled = true;
    board.externalSleepConfirmed = true; // MDD3A has no nSLEEP input.
    board.pwmFrequencyHz = 10000;
    board.motors[0].in1 = 25; // MDD3A M1A
    board.motors[0].in2 = 26; // MDD3A M1B
    board.motors[0].encoderEnabled = true;
    board.motors[0].encoderA = 18;
    board.motors[0].encoderB = 19;
    board.motors[1].in1 = 27; // MDD3A M2A
    board.motors[1].in2 = 23; // MDD3A M2B
    board.motors[1].encoderEnabled = true;
    board.motors[1].encoderA = 32;
    board.motors[1].encoderB = 33;
    const uint32_t now = millis();
    hardwareReady = initializeRobot(config, now) && initializeHardware(board, now);
    resetEncoderReport(millis());
    Serial.println(hardwareReady ? "READY MOTOR TEST" : "ERR HARDWARE");
    printHelp();
}

void loop() {
    readSerial();
    const uint32_t now = millis();
    bool finished[kMotorCount] = {};
    for (int id = 0; id < kMotorCount; ++id) {
        MotorRun& run = motorRuns[id];
        if (run.running && now - run.startedMs >= run.durationMs) {
            run.running = false;
            stopMotor(id, StopMode::Coast, now);
            finished[id] = true;
        }
    }
    updateRobot(now);
    if (!hardwareReady) return;
    if (!readHardwareEncoders(now) || !applyHardwareOutputs(now)) {
        hardwareReady = false;
        for (MotorRun& run : motorRuns) run.running = false;
        Serial.println("ERR HARDWARE");
        return;
    }
    for (int id = 0; id < kMotorCount; ++id) {
        if (finished[id]) Serial.printf("OK DONE motor=%d\n", id + 1);
    }
    reportEncoders(now);
}
