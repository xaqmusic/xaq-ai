#pragma once
// TofPair — two ST time-of-flight parts that both power up at I2C 0x29.
//
// The belly VL53L0X (Vl53l0x.hpp) and the 8x8 multizone part (VL53L5CX family, device
// id 0xF0 / revision 0x02) share one bus and one power-on address, and each forgets a
// changed address when it loses power.  The belly part's XSHUT pin is wired to a GPIO
// (HAT D0 = GPIO17, fitted 2026-12-05); the 8x8's LPn is not wired.  So the sequence is
//
//   1. XSHUT low           the belly part leaves the bus
//   2. 8x8: 0x29 -> 0x2A   it is alone at 0x29, so the write reaches only it
//   3. XSHUT high          the belly part boots at 0x29, where its driver expects it
//
// The belly part keeps its address and its driver is untouched.  After step 3 the belly
// part has been through a hardware reset and needs its full init().
//
// WHAT A RESET DOES LATER.  A belly reset returns it to 0x29: no clash.  An 8x8 reset
// returns IT to 0x29, on top of the belly part, and every belly read is then two chips
// answering at once.  The sign is the 8x8's address going silent; the cure is this same
// sequence again, followed by a belly init().
//
// Measured on the robot 2026-12-05 (bench, benchd stopped): with XSHUT low 0x29 still
// answered and read id F0 02; after the move 0x2A read F0 02; with XSHUT high 0x29 read
// model id EE.  The 8x8 answers a VL53L0X-style one-byte read of 0xC0 with a byte that
// is not EE (0x35 seen), which is what step 1's check relies on.
#include "ogma/hw/I2cBus.hpp"

#include <cstdint>
#include <functional>
#include <string>

namespace ogma::hw {

struct TofPair {
    static constexpr uint8_t ADDR_POWER_ON = 0x29;   // both parts
    static constexpr uint8_t ADDR_8X8      = 0x2A;   // where the 8x8 is moved to
    static constexpr uint8_t ID_8X8        = 0xF0;
    static constexpr uint8_t REV_8X8       = 0x02;

    enum class Outcome {
        AlreadySplit,      // the 8x8 already answers at ADDR_8X8; XSHUT was left high
        Split,             // moved it now; the belly part was reset and needs init()
        No8x8,             // nothing answered at 0x29 with the belly part shut down
        XshutIneffective,  // the belly part still answered with XSHUT low: not wired
        Failed,            // an unknown device at 0x29, or the move did not verify
    };
    struct Result {
        Outcome     outcome = Outcome::Failed;
        bool        belly_was_reset = false;   // XSHUT went low during this call
        std::string detail;
    };
    static const char* name(Outcome o);

    // True when the device at `addr` reads the 8x8's id and revision.  A NACK is false.
    static bool is_8x8(I2cBus& bus, uint8_t addr);

    // The sequence above.  `xshut(level)` drives the belly part's XSHUT pin.  Never
    // throws: every bus failure ends in XSHUT high and an Outcome.
    static Result split(I2cBus& bus, const std::function<void(bool)>& xshut,
                        uint8_t addr_8x8 = ADDR_8X8);
};

// One GPIO output line, requested once and held for the object's lifetime (kernel GPIO
// character-device uAPI v2, the same path McuReset uses).  Throws if the line is taken.
class GpioOut {
public:
    GpioOut(unsigned line, bool initial_high, const std::string& consumer,
            const std::string& chip = "/dev/gpiochip0");
    ~GpioOut();
    GpioOut(const GpioOut&) = delete;
    GpioOut& operator=(const GpioOut&) = delete;
    void set(bool high);
private:
    int fd_ = -1;
};

} // namespace ogma::hw
