#ifndef ARDUINO_H
#define ARDUINO_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <chrono>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.295779513082320876798154814105f
#endif

#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295769236907684886f
#endif

#ifndef constrain
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#endif

// Giả lập đồng hồ thời gian thực millis() trên PC
static inline uint32_t millis() {
    using namespace std::chrono;
    static auto start_time = steady_clock::now();
    auto now = steady_clock::now();
    return (uint32_t)duration_cast<milliseconds>(now - start_time).count();
}

static inline uint32_t micros() {
    using namespace std::chrono;
    static auto start_time = steady_clock::now();
    auto now = steady_clock::now();
    return (uint32_t)duration_cast<microseconds>(now - start_time).count();
}

#endif // ARDUINO_H
