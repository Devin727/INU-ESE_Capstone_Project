#include <cassert>
#include "../test_motor.cpp"

bool encoderOk = true;
bool outputOk = true;

bool initializeHardware(const BoardSettings&, uint32_t) { return true; }
bool readHardwareEncoders(uint32_t) { return encoderOk; }
bool applyHardwareOutputs(uint32_t) {
    Serial.println("APPLY");
    return outputOk;
}

void tick(uint32_t elapsed, const std::string& input = "") {
    clockMs += elapsed;
    Serial.input = input;
    Serial.output.clear();
    loop();
}

void startBoth() {
    tick(0, "M1 30 2.5 30\nM2 30 30 30\n");
    tick(100);
    for (int id = 0; id < 2; ++id) assert(getMotorState(id)->appliedPercent > 0);
}

void checkStopped() {
    for (int id = 0; id < 2; ++id) {
        assert(!motorRuns[id].running);
        assert(getMotorState(id)->targetPowerPercent == 0);
        assert(getMotorState(id)->appliedPercent == 0);
    }
}

int main() {
    setup();
    for (const char* command : {"stop", "STOP now", "s", "S", "StOp"}) {
        startBoth();
        tick(1, std::string(command) + "\r\n");
        checkStopped();
        assert(Serial.output.find("APPLY\nOK STOP") == 0);
    }
    for (const char* command : {"bad", "ENC BAD", "M1 20 0 30", "M2 20 30.01 30",
                                "20 0.0001 30", "20 nan 30", "20 2 30 extra"}) {
        startBoth();
        tick(1, std::string(command) + "\n");
        checkStopped();
        assert(Serial.output.find("APPLY\nERR") == 0);
    }
    startBoth();
    tick(1, std::string(64, 'X'));
    checkStopped();
    tick(1, "M1 30 2 30\n"); // Ignore the rest of the oversized line.
    checkStopped();

    clockMs = UINT32_MAX - 1000;
    startBoth();
    tick(2399);
    assert(motorRuns[0].running);
    tick(1);
    assert(Serial.output.find("APPLY\nOK DONE motor=1") == 0);
    assert(!motorRuns[0].running && motorRuns[1].running);
    tick(27500);
    checkStopped();
    assert(Serial.output.find("APPLY\nOK DONE motor=2") == 0);

    for (int failure = 0; failure < 2; ++failure) {
        encoderOk = true;
        outputOk = true;
        setup();
        tick(0, "M1 20 0.001 20\nM2 20 0.001 20\n");
        assert(motorRuns[0].running && motorRuns[1].running);
        encoderOk = failure != 0;
        outputOk = failure != 1;
        tick(1);
        assert(Serial.output.find("ERR HARDWARE") != std::string::npos);
        assert(Serial.output.find("OK DONE") == std::string::npos);
        assert(!hardwareReady);
    }
    std::puts("Motor bench regression tests passed.");
}
