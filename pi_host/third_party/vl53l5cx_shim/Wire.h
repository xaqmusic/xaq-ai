#pragma once
// Stand-in for Arduino's TwoWire.  ST's platform struct carries a TwoWire*; here it is
// the handle our own platform functions (src/Vl53l5cx.cpp) use to reach the I2cBus.
#include "ogma/hw/I2cBus.hpp"
#include <chrono>

class TwoWire {
public:
    ogma::hw::I2cBus* bus = nullptr;
    // ST's wait-for-answer loop has no exit of its own in this release; every platform
    // call checks this deadline and throws past it.
    std::chrono::steady_clock::time_point deadline{};
    std::size_t chunk = 256;      // data bytes per bus transaction (~6 ms at 400 kHz)
    int gap_ms = 0;               // pause between the chunks of one transfer, so another bus user gets in
};
