#pragma once
// Stand-in for the Arduino core, so ST's VL53L5CX library (stm32duino/VL53L5CX, fetched at
// build time, BSD-3-Clause) compiles unmodified on Linux.  Only what its headers and
// vl53l5cx_api.cpp name.  The pin calls do nothing: LPn is not wired on this robot.
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>

#define INPUT  0
#define OUTPUT 1
#define LOW    0
#define HIGH   1
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline void delay(unsigned long ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
