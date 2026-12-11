// TofPair — the address split of the belly VL53L0X and the 8x8, against a bus that
// models both parts: which one is powered, where each one answers, what each returns.
#include "ogma/hw/TofPair.hpp"

#include <gtest/gtest.h>
#include <stdexcept>
#include <vector>

using namespace ogma::hw;

namespace {
struct TwoTofBus : I2cBus {
    bool    have_belly = true, have_8x8 = true, xshut_wired = true;
    bool    xshut_high = true;
    uint8_t addr_8x8 = 0x29;
    int     belly_resets = 0;
    // 8x8 state
    uint8_t page = 0x02; uint16_t index = 0;
    // what the belly part was sent while it shared 0x29 with a 16-bit device
    std::vector<std::vector<uint8_t>> belly_writes;
    uint8_t belly_index = 0;

    bool belly_on() const { return have_belly && (xshut_high || !xshut_wired); }
    void xshut(bool high) {
        if (xshut_wired && high && !xshut_high) ++belly_resets;
        xshut_high = high;
    }
    void write(uint8_t addr, const std::vector<uint8_t>& b) override {
        const bool to_belly = belly_on() && addr == 0x29;
        const bool to_8x8   = have_8x8 && addr == addr_8x8;
        if (!to_belly && !to_8x8) throw std::runtime_error("NACK");
        if (to_belly) { belly_writes.push_back(b); if (!b.empty()) belly_index = b[0]; }
        if (to_8x8) {
            if (b.size() == 1) { index = uint16_t(b[0] << 8); return; }
            index = uint16_t((b[0] << 8) | b[1]);
            if (b.size() == 3) {
                if (index == 0x7FFF) page = b[2];
                else if (index == 0x0004 && page == 0x00) addr_8x8 = b[2];
            }
        }
    }
    uint8_t read_byte(uint8_t addr) override { return read_bytes(addr, 1)[0]; }
    std::vector<uint8_t> read_bytes(uint8_t addr, std::size_t n) override {
        if (belly_on() && addr == 0x29 && !(have_8x8 && addr_8x8 == 0x29))
            return std::vector<uint8_t>(n, belly_index == 0xC0 ? 0xEE : 0x00);
        if (have_8x8 && addr == addr_8x8) {
            std::vector<uint8_t> out(n, 0x35);
            if (page == 0x00 && index == 0x0000) { out[0] = 0xF0; if (n > 1) out[1] = 0x02; }
            return out;
        }
        throw std::runtime_error("NACK");
    }
};
TofPair::Result run(TwoTofBus& bus) { return TofPair::split(bus, [&](bool h) { bus.xshut(h); }); }
}

TEST(TofPair, MovesThe8x8AndLeavesTheBellyPartAtItsOwnAddress) {
    TwoTofBus bus;
    const auto r = run(bus);
    EXPECT_EQ(r.outcome, TofPair::Outcome::Split);
    EXPECT_TRUE(r.belly_was_reset);
    EXPECT_EQ(bus.addr_8x8, TofPair::ADDR_8X8);
    EXPECT_EQ(bus.page, 0x02);                 // left on the page the ranging driver expects
    EXPECT_TRUE(bus.xshut_high);
    EXPECT_EQ(bus.belly_resets, 1);
    // The belly part was off the bus for every write of the move.
    EXPECT_TRUE(bus.belly_writes.empty());
}

TEST(TofPair, ASecondCallFindsThePairSplitAndDoesNotResetTheBellyPart) {
    TwoTofBus bus;
    run(bus);
    const auto r = run(bus);
    EXPECT_EQ(r.outcome, TofPair::Outcome::AlreadySplit);
    EXPECT_FALSE(r.belly_was_reset);
    EXPECT_EQ(bus.belly_resets, 1);
}

TEST(TofPair, AnEightByEightThatResetIsMovedAgain) {
    TwoTofBus bus;
    run(bus);
    bus.addr_8x8 = 0x29; bus.page = 0x02;      // it lost power and came back
    const auto r = run(bus);
    EXPECT_EQ(r.outcome, TofPair::Outcome::Split);
    EXPECT_EQ(bus.addr_8x8, TofPair::ADDR_8X8);
    EXPECT_EQ(bus.belly_resets, 2);
}

TEST(TofPair, WithNo8x8TheBellyPartIsReleasedAndNothingIsWrittenToIt) {
    TwoTofBus bus; bus.have_8x8 = false;
    const auto r = run(bus);
    EXPECT_EQ(r.outcome, TofPair::Outcome::No8x8);
    EXPECT_TRUE(bus.xshut_high);
    EXPECT_TRUE(bus.belly_writes.empty());
}

TEST(TofPair, AnUnwiredXshutIsReportedAndTheBellyPartSeesOnlyTheIdRead) {
    TwoTofBus bus; bus.have_8x8 = false; bus.xshut_wired = false;
    const auto r = run(bus);
    EXPECT_EQ(r.outcome, TofPair::Outcome::XshutIneffective);
    ASSERT_EQ(bus.belly_writes.size(), 1u);
    EXPECT_EQ(bus.belly_writes[0], std::vector<uint8_t>{0xC0});
}

TEST(TofPair, AThrowingPinEndsInFailedNotAnException) {
    TwoTofBus bus;
    const auto r = TofPair::split(bus, [](bool h) { if (!h) throw std::runtime_error("gpio"); });
    EXPECT_EQ(r.outcome, TofPair::Outcome::Failed);
    EXPECT_EQ(r.detail, "gpio");
}
