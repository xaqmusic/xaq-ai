#pragma once
// Vl53l5cx — ST VL53L5CX 8x8 multizone time-of-flight sensor.
//
// Unlike Vl53l0x this is NOT a transcription of the wire protocol.  The part runs
// firmware that the host uploads at every power-up (about 86 KB, ~2.5 s at 400 kHz) and
// then speaks a block protocol to it; ST's own API is compiled unmodified from
// stm32duino/VL53L5CX (BSD-3-Clause, fetched at build time) and this class is the seam
// between it and I2cBus.  None of ST's headers leak out of the .cpp.
//
// The part powers up at 0x29, the belly VL53L0X's address; TofPair moves it to 0x2A
// first, and this class expects to find it there.
//
// Every zone carries ST's target status.  5 is a valid range and 9 is valid with a
// large pulse; anything else is a distance that should not be used, and it looks
// exactly like a good one.  `valid` is that test, and the raw status rides beside it.
//
// ⚠ BUS COST.  One 8x8 frame is ~700 bytes: about 16 ms of bus time at 400 kHz, in
// 256-byte transactions of ~6 ms.  That is most of a 20 ms servo tick, so this class is
// a bench instrument until that cost has been designed for; it is not yet in benchd.
#include "ogma/hw/I2cBus.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace ogma::hw {

class Vl53l5cx {
public:
    static constexpr uint8_t ADDR_MOVED = 0x2A;
    static constexpr int ZONES = 64;

    struct Frame {
        std::array<int16_t, ZONES>  distance_mm{};
        std::array<uint8_t, ZONES>  status{};        // ST target status, raw
        std::array<bool, ZONES>     valid{};         // status 5 or 9, and a target detected
        std::array<uint16_t, ZONES> sigma_mm{};      // the part's own range uncertainty
        std::array<uint32_t, ZONES> signal_kcps{};   // return rate per SPAD
        std::array<uint8_t, ZONES>  targets{};       // targets detected in the zone (0 or 1)
    };

    Vl53l5cx(I2cBus& bus, uint8_t addr = ADDR_MOVED);
    // Data bytes per bus transaction (default 256, ~6 ms at 400 kHz) and the pause between
    // the chunks of one transfer.  A caller sharing the bus with a 50 Hz servo tick sets
    // the chunk small AND a pause: the tick makes a dozen transactions of its own, and
    // without the pause each of them queues behind one chunk (measured 2026-12-05: tick
    // p95 from 14 % to 80 % of its budget with 64-byte chunks and no pause).
    void set_chunk(std::size_t bytes, int gap_ms = 0);
    ~Vl53l5cx();

    // Identify, upload firmware, load the part's own calibration.  Throws on failure.
    void init();
    // 8x8, continuous.  The part allows 1..15 Hz at this resolution.
    void start(int hz = 10);
    void stop();
    // Non-blocking: false when no new frame is waiting.
    bool read_ready(Frame& out);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace ogma::hw
