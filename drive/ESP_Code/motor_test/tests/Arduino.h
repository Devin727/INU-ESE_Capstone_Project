#pragma once

#include <cstdint>
#include <cstdio>
#include <string>

// Native test double for the bench sketch's clock and serial port.
inline uint32_t clockMs = 0;
inline uint32_t millis() { return clockMs; }

struct TestSerial {
    std::string input;
    std::string output;

    void begin(unsigned) {}
    int available() const { return static_cast<int>(input.size()); }
    int read() {
        const char byte = input.front();
        input.erase(0, 1);
        return byte;
    }
    void println(const char* message) { output += std::string(message) + '\n'; }
    template <typename... Args>
    void printf(const char* format, Args... args) {
        char buffer[256];
        std::snprintf(buffer, sizeof(buffer), format, args...);
        output += buffer;
    }
};

inline TestSerial Serial;
