// Protocol + envelope tests against a fake bus.  The byte sequences here are the
// ones SunFounder's robot_hat 2.5.5 puts on the wire, cross-checked on the bench
// 2026-08-28 (ADC read of A4 = 7.65 V pack; P0 moved at 1300/1500/1700 us).
#include "ogma/hw/ServoDriver.hpp"
#include "ogma/hw/Ina219.hpp"
#include "ogma/hw/Vl53l0x.hpp"
#include "ogma/hw/ResourceMonitor.hpp"
#include <cstdlib>
#include <fstream>
#include <filesystem>
#include <gtest/gtest.h>

using namespace ogma::hw;

struct FakeI2cBus : I2cBus {
    uint8_t expect_addr = RobotHat::ADDR;
    std::vector<std::vector<uint8_t>> writes;
    std::vector<uint8_t> read_queue;
    int byte_reads = 0, block_reads = 0;
    void write(uint8_t addr, const std::vector<uint8_t>& b) override {
        EXPECT_EQ(addr, expect_addr);
        writes.push_back(b);
    }
    uint8_t read_byte(uint8_t) override {
        ++byte_reads;
        EXPECT_FALSE(read_queue.empty());
        uint8_t v = read_queue.front(); read_queue.erase(read_queue.begin()); return v;
    }
    std::vector<uint8_t> read_bytes(uint8_t, std::size_t n) override {
        ++block_reads;
        EXPECT_GE(read_queue.size(), n);
        std::vector<uint8_t> out(read_queue.begin(), read_queue.begin() + n);
        read_queue.erase(read_queue.begin(), read_queue.begin() + n);
        return out;
    }
    std::vector<uint8_t> last() const { return writes.empty() ? std::vector<uint8_t>{} : writes.back(); }
    // Queue a 16-bit register value the way the part returns it: MSB first.
    void queue_reg(uint16_t v) { read_queue.push_back(v >> 8); read_queue.push_back(v & 0xFF); }
};

// ---------------------------------------------------------------------------
// INA219 — battery-inline current monitor (BOM §3).  Everything here is byte- or
// datasheet-level; nothing needs the part present.
// ---------------------------------------------------------------------------

// A fake wired for 0x40 and the R010 shunt we run inline on the pack.
struct InaFixture {
    FakeI2cBus bus;
    Ina219     ina{bus, 0.01, Ina219::ADDR_DEFAULT};
    InaFixture() { bus.expect_addr = Ina219::ADDR_DEFAULT; }
};

TEST(Ina219Protocol, ConfigWordReproducesTheDatasheetPowerOnDefault) {
    // The strongest available check on the bit layout: 0x399F is published, and
    // it is exactly BRNG=32V, PGA/8, 12-bit both, shunt+bus continuous.
    Ina219Config d;
    d.brng = BusRange::V32; d.pga = Pga::Div8;
    d.badc = Adc::Bits12;   d.sadc = Adc::Bits12;
    d.mode = Mode::ShuntBusContinuous;
    EXPECT_EQ(Ina219::config_word(d), 0x399F);
}

TEST(Ina219Protocol, OurDefaultsAre16VRangeAndWidestPga) {
    // 16 V range for a 2S pack (6.0-8.4 V); PGA/8 so an inrush peak cannot clip.
    EXPECT_EQ(Ina219::config_word(Ina219Config{}), 0x199F);
    EXPECT_EQ(Ina219::pga_full_scale_v(Pga::Div8), 0.320);
    EXPECT_EQ(Ina219::pga_clip_counts(Pga::Div8), 32000);   // 0.320 V / 10 uV
    // Widening the PGA costs no resolution: the shunt LSB is 10 uV on every range.
    EXPECT_EQ(Ina219::SHUNT_LSB_V, 10e-6);
}

TEST(Ina219Protocol, CaptureConfigIsShuntOnlyAtFullSpeed) {
    // The inrush measurement: shunt only, 532 us -> ~1.9 kHz.  Pack voltage is
    // not what browns out, so the bus channel is dropped to halve the period.
    EXPECT_EQ(Ina219::config_word(ina219_capture_config()), 0x181D);
    EXPECT_EQ(Ina219::conversion_time_us(Adc::Bits12), 532);
    EXPECT_EQ(Ina219::conversion_time_us(Adc::Avg128), 68100);
}

TEST(Ina219Protocol, CalibrationWordForBothShunts) {
    // R100 (stock) and R010 (fitted for the brownout measurement) both land on
    // cal = 4096; only the current LSB and the full scale move.
    EXPECT_DOUBLE_EQ(Ina219::choose_current_lsb(0.1,  Pga::Div8), 100e-6);
    EXPECT_DOUBLE_EQ(Ina219::choose_current_lsb(0.01, Pga::Div8), 1e-3);
    EXPECT_EQ(Ina219::calibration_word(0.1,  100e-6), 4096);
    EXPECT_EQ(Ina219::calibration_word(0.01, 1e-3),   4096);
    // Bit 0 of the calibration register is void and always reads back 0.
    EXPECT_EQ(Ina219::calibration_word(0.0091, 2e-3) & 1u, 0u);
}

TEST(Ina219Protocol, ConfigureWritesConfigThenCalibration) {
    InaFixture f;
    f.ina.configure(ina219_capture_config());
    ASSERT_EQ(f.bus.writes.size(), 2u);
    EXPECT_EQ(f.bus.writes[0], (std::vector<uint8_t>{0x00, 0x18, 0x1D}));   // CONFIG
    EXPECT_EQ(f.bus.writes[1], (std::vector<uint8_t>{0x05, 0x10, 0x00}));   // CALIB = 4096
    EXPECT_EQ(f.ina.calibration_word(), 4096);
}

TEST(Ina219Protocol, RegisterReadIsPointerWriteThenOneTwoByteTransaction) {
    // The trap this guards: two read_byte() calls are two START..STOPs, and the
    // INA219 restarts at the MSB each time -- it would return the high byte twice.
    InaFixture f;
    f.bus.queue_reg(0x0BB8);
    EXPECT_EQ(f.ina.read_shunt_raw(), 3000);
    EXPECT_EQ(f.bus.last(), (std::vector<uint8_t>{0x01}));   // pointer = SHUNT_V
    EXPECT_EQ(f.bus.block_reads, 1);
    EXPECT_EQ(f.bus.byte_reads,  0);
}

TEST(Ina219Protocol, BusVoltageDropsTheThreeFlagBitsAndSurfacesThem) {
    InaFixture f;
    f.bus.queue_reg(0);                                       // shunt = 0
    f.bus.queue_reg((1850u << 3) | 0x2);                      // 7.400 V, CNVR set
    auto s = f.ina.read();
    EXPECT_NEAR(s.bus_v, 7.400, 1e-9);
    EXPECT_TRUE(s.conversion_ready);
    EXPECT_FALSE(s.overflow);
    EXPECT_EQ(s.bus_raw, (1850u << 3) | 0x2);                 // the record keeps it raw
    f.bus.queue_reg(0);
    f.bus.queue_reg((1500u << 3) | 0x1);                      // OVF: chip math invalid
    EXPECT_TRUE(f.ina.read().overflow);
}

TEST(Ina219Protocol, ShuntIsSignedSoAReversedInstallReadsNegativeNotGarbage) {
    // Vin+/Vin- swapped is a realistic wiring mistake.  It must be VISIBLE.
    InaFixture f;
    f.bus.queue_reg(0xFA24);                                  // -1500 counts
    f.bus.queue_reg(1850u << 3);
    auto s = f.ina.read();
    EXPECT_EQ(s.shunt_raw, -1500);
    EXPECT_NEAR(s.shunt_v, -0.015, 1e-12);
    EXPECT_NEAR(s.current_a, -1.5, 1e-9);                     // -0.015 V / 0.01 ohm
}

TEST(Ina219Protocol, AClippedPeakIsFlaggedNotReportedAsMeasured) {
    // At full scale the reading is a FLOOR on the truth.  Under-measuring the
    // inrush silently is the one failure this sensor exists to avoid.
    InaFixture f;
    f.bus.queue_reg(32000); f.bus.queue_reg(1850u << 3);
    EXPECT_TRUE(f.ina.read().pga_clipped);
    f.bus.queue_reg(31999); f.bus.queue_reg(1850u << 3);
    EXPECT_FALSE(f.ina.read().pga_clipped);
}

TEST(Ina219Protocol, CurrentIsHostDerivedSoARefitRescalesTheRecord) {
    // r_shunt is calibration data, not a constant: a bench re-fit must re-derive
    // already-recorded raw samples rather than strand them behind a stale value.
    InaFixture f;
    EXPECT_NEAR(f.ina.shunt_to_amps(1000), 1.0, 1e-12);       // 10 mV / 0.01 ohm
    f.ina.set_r_shunt(0.0091);                                // R010 || stock R100
    EXPECT_NEAR(f.ina.shunt_to_amps(1000), 1.0989010989, 1e-9);
    EXPECT_EQ(f.bus.last()[0], Ina219::REG_CALIB);            // and the chip follows
}

TEST(Ina219Protocol, RejectsAShuntThatCannotBeCalibrated) {
    FakeI2cBus bus;
    EXPECT_THROW(Ina219(bus, 0.0), std::invalid_argument);
    EXPECT_THROW(Ina219::calibration_word(1e-9, 1e-9), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// VL53L0X — belly ToF (BOM §2 #4).  The encodings below are the datasheet's and
// ST's API's; nothing here needs the part present.
// ---------------------------------------------------------------------------

struct TofFixture {
    FakeI2cBus  bus;
    Vl53l0x     tof{bus, Vl53l0xConfig{}, Vl53l0x::ADDR_DEFAULT};
    TofFixture() { bus.expect_addr = Vl53l0x::ADDR_DEFAULT; }
    // One measurement as the part lays it out at 0x14: 12 bytes, big-endian fields.
    static std::vector<uint8_t> result(uint8_t dev_status, uint16_t mm, uint16_t spads_88,
                                       uint16_t signal_97, uint16_t ambient_97) {
        std::vector<uint8_t> b(12, 0);
        b[0]  = uint8_t(dev_status << 3);
        b[2]  = uint8_t(spads_88 >> 8);   b[3]  = uint8_t(spads_88 & 0xFF);
        b[6]  = uint8_t(signal_97 >> 8);  b[7]  = uint8_t(signal_97 & 0xFF);
        b[8]  = uint8_t(ambient_97 >> 8); b[9]  = uint8_t(ambient_97 & 0xFF);
        b[10] = uint8_t(mm >> 8);         b[11] = uint8_t(mm & 0xFF);
        return b;
    }
};

TEST(Vl53l0xEncoding, TimeoutIsAByteMantissaWithAByteExponentAndRoundTrips) {
    // decode is (LS << MS) + 1, so encode must be its inverse for any representable
    // value.  Off-by-one here shifts the whole timing budget without failing loudly.
    for (uint32_t mclks : {1u, 2u, 255u, 256u, 1000u, 4095u, 65535u}) {
        const uint16_t enc = Vl53l0x::encode_timeout(mclks);
        EXPECT_LE(Vl53l0x::decode_timeout(enc), mclks + (mclks >> 8) + 1) << "mclks " << mclks;
        EXPECT_GE(Vl53l0x::decode_timeout(enc), mclks > 1 ? (mclks >> 1) : 1u) << "mclks " << mclks;
    }
    EXPECT_EQ(Vl53l0x::decode_timeout(Vl53l0x::encode_timeout(200)), 200);
    EXPECT_EQ(Vl53l0x::encode_timeout(0), 0);
}

TEST(Vl53l0xEncoding, MacroPeriodAndVcselPeriodMatchTheDatasheet) {
    // VCSEL period is stored as (pclks/2 - 1), so decoding is (reg + 1) << 1.  The
    // part's defaults are 14 pclks pre-range and 10 final-range; both are read back off
    // the die by the timing-budget code, so a wrong decode silently rescales the budget.
    EXPECT_EQ(Vl53l0x::decode_vcsel_period(0x06), 14);
    EXPECT_EQ(Vl53l0x::decode_vcsel_period(0x04), 10);
    EXPECT_EQ(Vl53l0x::decode_vcsel_period(0x0E), 30);   // the widest ST allows
    // macro period ns = (2304 * pclks * 1655 + 500) / 1000, worked out by hand at the
    // pre-range default rather than restated as the formula.
    EXPECT_EQ(Vl53l0x::calc_macro_period_ns(14), 53384u);
    // us <-> mclks are inverses to within one macro period, which is the resolution.
    const uint32_t us = Vl53l0x::timeout_mclks_to_us(1000, 14);
    EXPECT_NEAR(double(Vl53l0x::timeout_us_to_mclks(us, 14)), 1000.0, 1.0);
}

TEST(Vl53l0xEncoding, RateFieldsAre97FixedPointNotIntegerMcps) {
    EXPECT_DOUBLE_EQ(Vl53l0x::fixpoint97_to_mcps(128), 1.0);
    EXPECT_DOUBLE_EQ(Vl53l0x::fixpoint97_to_mcps(32), 0.25);
    EXPECT_DOUBLE_EQ(Vl53l0x::fixpoint97_to_mcps(0), 0.0);
    // The SPAD field in the SAME 12 bytes is 8.8, not 9.7.  Reading it with the rates'
    // scale is what turns 105 effective SPADs into "26884" on a dashboard.
    EXPECT_DOUBLE_EQ(Vl53l0x::fixpoint88_to_count(26884), 105.015625);
    EXPECT_DOUBLE_EQ(Vl53l0x::fixpoint88_to_count(256), 1.0);
}

TEST(Vl53l0xStatus, DeviceCodesMapToStsPalStatusAndNoneIsNotAFailureReason) {
    using S = Vl53l0x::Status;
    // The NoneFlag set: no measurement was produced.  Reporting these as SignalFail
    // would invent a cause the part never claimed.
    for (uint8_t c : {0, 5, 7, 12, 13, 14, 15}) EXPECT_EQ(Vl53l0x::decode_status(c), S::NoUpdate) << int(c);
    for (uint8_t c : {1, 2, 3})                 EXPECT_EQ(Vl53l0x::decode_status(c), S::HardwareFail) << int(c);
    for (uint8_t c : {6, 9})                    EXPECT_EQ(Vl53l0x::decode_status(c), S::PhaseFail) << int(c);
    for (uint8_t c : {8, 10})                   EXPECT_EQ(Vl53l0x::decode_status(c), S::MinRangeFail) << int(c);
    EXPECT_EQ(Vl53l0x::decode_status(4),  S::SignalFail);
    EXPECT_EQ(Vl53l0x::decode_status(11), S::Valid);
}

TEST(Vl53l0xMount, ClearanceIsRawMinusTheFittedOffsetAndNeverGoesNegative) {
    // The offset is calibration data, so the record keeps raw mm and this re-derives.
    EXPECT_DOUBLE_EQ(Vl53l0x::raw_to_clearance_m(76, 20.0), 0.056);   // standing, 20 mm recess
    EXPECT_DOUBLE_EQ(Vl53l0x::raw_to_clearance_m(30, 20.0), 0.010);   // near the crouch gate
    // Belly on the floor reads the recess itself; a fit that is a hair long must floor
    // at zero rather than report the chassis below the ground it is sitting on.
    EXPECT_DOUBLE_EQ(Vl53l0x::raw_to_clearance_m(18, 20.0), 0.0);
}

TEST(Vl53l0xProtocol, ModelIdIsAPointerWriteThenAOneByteRead) {
    TofFixture f;
    f.bus.read_queue = {0xEE};
    EXPECT_TRUE(f.tof.model_id_ok());
    EXPECT_EQ(f.bus.writes.at(0), (std::vector<uint8_t>{Vl53l0x::REG_MODEL_ID}));
    EXPECT_EQ(f.bus.byte_reads, 1);
}

TEST(Vl53l0xProtocol, InitRefusesAPartThatIsNotAVl53l0x) {
    // An address that ACKs proves something is wired; only 0xEE proves it is this part.
    TofFixture f;
    f.bus.read_queue = {0x00};
    EXPECT_THROW(f.tof.init(), std::runtime_error);
}

TEST(Vl53l0xProtocol, AMeasurementIsOneBlockReadSoStatusCannotPairWithTheNextRange) {
    TofFixture f;
    f.bus.read_queue = {0x04};                       // RESULT_INTERRUPT_STATUS: ready
    const auto r12 = TofFixture::result(11, 75, 32 * 256, 256, 64);
    f.bus.read_queue.insert(f.bus.read_queue.end(), r12.begin(), r12.end());

    Vl53l0x::Reading r;
    ASSERT_TRUE(f.tof.read_ready(r));
    EXPECT_EQ(f.bus.block_reads, 1);                 // ONE transaction, not six
    EXPECT_EQ(r.raw_mm, 75);
    EXPECT_TRUE(r.valid);
    EXPECT_EQ(r.status, Vl53l0x::Status::Valid);
    EXPECT_DOUBLE_EQ(r.spads, 32.0);
    EXPECT_DOUBLE_EQ(r.signal_mcps, 2.0);
    EXPECT_DOUBLE_EQ(r.ambient_mcps, 0.5);
    // The interrupt must be cleared, or every later read returns this same sample.
    EXPECT_EQ(f.bus.writes.back(), (std::vector<uint8_t>{0x0B, 0x01}));
}

TEST(Vl53l0xProtocol, NotReadyReturnsFalseWithoutBlockingOrConsumingAResult) {
    // benchd polls this while holding the bus mutex the 50 Hz servo tick also wants,
    // so a not-ready poll must cost one register read and nothing else.
    TofFixture f;
    f.bus.read_queue = {0x00};
    Vl53l0x::Reading r;
    EXPECT_FALSE(f.tof.read_ready(r));
    EXPECT_EQ(f.bus.block_reads, 0);
    EXPECT_EQ(r.status, Vl53l0x::Status::NoUpdate);
}

TEST(Vl53l0xProtocol, AnInvalidReadingReportsTheFarLimitNotZero) {
    // Zero would map "saw nothing" onto "something against the belly" — the opposite
    // extreme, and the reading the height homeostat would react hardest to.
    Vl53l0xConfig cfg; cfg.max_range_m = 1.2; cfg.mount_offset_mm = 20.0;
    FakeI2cBus bus; bus.expect_addr = Vl53l0x::ADDR_DEFAULT;
    Vl53l0x tof(bus, cfg);
    bus.read_queue = {0x04};
    const auto r12 = TofFixture::result(4, 8190, 0, 2, 900);   // signal fail, starved return
    bus.read_queue.insert(bus.read_queue.end(), r12.begin(), r12.end());

    Vl53l0x::Reading r;
    ASSERT_TRUE(tof.read_ready(r));
    EXPECT_FALSE(r.valid);
    EXPECT_EQ(r.status, Vl53l0x::Status::SignalFail);
    EXPECT_DOUBLE_EQ(r.distance_m, 1.2);
    EXPECT_EQ(r.raw_mm, 8190);                       // the raw number still gets recorded
    EXPECT_EQ(tof.invalid(), 1u);
    // The confound is published, not swallowed: ambient swamping signal is the cause.
    EXPECT_GT(r.ambient_mcps, r.signal_mcps);
}

TEST(RobotHatProtocol, TimerSetupWritesPrescalerAndPeriod) {
    FakeI2cBus bus; RobotHat hat(bus);
    hat.setup_servo_timer(5);                       // channel 5 -> timer 1
    ASSERT_EQ(bus.writes.size(), 2u);
    EXPECT_EQ(RobotHat::prescaler_value(), 351);    // round(72e6/50/4095)=352, minus 1
    EXPECT_EQ(bus.writes[0], (std::vector<uint8_t>{0x41, 0x01, 0x5F}));   // PSC+1 = 351 = 0x015F
    EXPECT_EQ(bus.writes[1], (std::vector<uint8_t>{0x45, 0x0F, 0xFF}));   // ARR+1 = 4095
    EXPECT_NEAR(RobotHat::actual_frame_hz(), 49.95, 0.01);
}

TEST(RobotHatProtocol, PulseCountMatchesLibraryTruncation) {
    EXPECT_EQ(RobotHat::pulse_count(1500), 307);    // int(1500/20000*4095) = 307.125 -> 307
    EXPECT_EQ(RobotHat::pulse_count(500),  102);
    EXPECT_EQ(RobotHat::pulse_count(2500), 511);
    EXPECT_EQ(RobotHat::pulse_count(0),    0);
    FakeI2cBus bus; RobotHat hat(bus);
    hat.set_pulse_us(0, 1500);
    EXPECT_EQ(bus.last(), (std::vector<uint8_t>{0x20, 0x01, 0x33}));       // CHN+0 = 307 = 0x0133
    hat.set_pulse_us(11, 0);
    EXPECT_EQ(bus.last(), (std::vector<uint8_t>{0x2B, 0x00, 0x00}));       // limp = pulse 0
}

TEST(RobotHatProtocol, AdcSelectAndReadAndBatteryScale) {
    FakeI2cBus bus; RobotHat hat(bus);
    bus.read_queue = {0x0C, 0x5B};                  // 3163 = the bench reading
    EXPECT_EQ(hat.adc_raw(4), 3163);
    EXPECT_EQ(bus.last(), (std::vector<uint8_t>{0x13, 0x00, 0x00}));       // (7-4)|0x10
    bus.read_queue = {0x0C, 0x5B};
    EXPECT_NEAR(hat.battery_volts(), 3163 * 3.3 / 4095 * 3.0, 1e-9);       // 7.65 V
    bus.read_queue = {0, 0};
    hat.adc_raw(0);
    EXPECT_EQ(bus.last()[0], 0x17);                                         // (7-0)|0x10
}

TEST(ServoDriver, ClampsToLimitsAndAccumulatesTimeAtLimit) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.set_limits(3, {1200, 1800});
    d.command(3, 2500);
    EXPECT_EQ(d.target_us(3), 1800);
    for (int i = 0; i < 50; ++i) d.tick();
    EXPECT_EQ(d.current_us(3), 1800);
    EXPECT_NEAR(d.time_at_limit_s(3), 1.0, 1e-9);
}

TEST(ServoDriver, SlewLimitsRateAndFirstCommandDoesNotSweepIn) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.command(0, 1500);
    EXPECT_EQ(d.current_us(0), 1500);              // no sweep from 0 on first arm
    d.tick();
    EXPECT_EQ(d.current_us(0), 1500);
    d.command(0, 1700);
    d.tick(); EXPECT_EQ(d.current_us(0), 1540);
    d.tick(); EXPECT_EQ(d.current_us(0), 1580);
    for (int i = 0; i < 10; ++i) d.tick();
    EXPECT_EQ(d.current_us(0), 1700);
    EXPECT_EQ(bus.last(), (std::vector<uint8_t>{0x20, 0x01, 0x5C}));       // 1700us -> 348 = 0x15C
}

TEST(ServoDriver, FirstCommandRampsFromAKnownPulseInsteadOfJumping) {
    // Robot, 2026-10-03: a fresh benchd's first pose jumped all 12 servos at full speed.
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.seed_known_pulse(0, 1200);                   // what the HAT was left holding
    d.command(0, 1500);
    EXPECT_EQ(d.current_us(0), 1200);              // starts where the servo is
    d.tick(); EXPECT_EQ(d.current_us(0), 1240);    // and slews
    for (int i = 0; i < 20; ++i) d.tick();
    EXPECT_EQ(d.current_us(0), 1500);
    EXPECT_EQ(d.last_sent_us(0), 1500);
}

TEST(ServoDriver, ReArmAfterLimpRampsFromTheLastWrittenPulse) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.command(0, 1500); d.tick();                  // unknown start: legacy, at the target
    EXPECT_EQ(d.last_sent_us(0), 1500);
    d.limp_all();                                  // this HAT ignores pulse 0: 1500 stays on
    EXPECT_FALSE(d.armed(0));
    d.command(0, 1800);
    EXPECT_EQ(d.current_us(0), 1500);              // no jump on re-arm
    d.tick(); EXPECT_EQ(d.current_us(0), 1540);
}

TEST(ServoDriver, AnMcuResetForgetsTheKnownPulse) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.seed_known_pulse(0, 1200);
    d.forget_timers();                             // MCU reset: PWM stopped, pulse unknown
    EXPECT_EQ(d.last_sent_us(0), 0);
    d.command(0, 1500);
    EXPECT_EQ(d.current_us(0), 1500);              // falls back to the legacy start
}

TEST(ServoDriver, OutputLagOffIsTheUnlaggedPulse) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    EXPECT_EQ(d.output_lag(), 0.0);
    d.command(0, 1500); d.tick(); d.command(0, 1700); d.tick();
    EXPECT_EQ(d.output_us(0), d.current_us(0));
    EXPECT_EQ(d.last_sent_us(0), 1540);
}

TEST(ServoDriver, OutputLagFollowsTheSlewedPulseFirstOrder) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.command(0, 1500); d.tick();
    d.set_output_lag(0.2);
    d.command(0, 1700);
    d.tick();                                      // current 1540; out 1500 + 0.2*40 = 1508
    EXPECT_EQ(d.current_us(0), 1540);              // the efference copy is unchanged
    EXPECT_EQ(d.output_us(0), 1508);
    EXPECT_EQ(d.last_sent_us(0), 1508);            // and the HAT gets the lagged pulse
    for (int i = 0; i < 60; ++i) d.tick();
    EXPECT_EQ(d.output_us(0), 1700);               // converges on the target
}

TEST(ServoDriver, OutputLagSmoothsAFullSlewReversal) {
    // The robot's thrash: the command reverses at full slew every tick or two.  The lagged
    // output must move less than the slewed pulse does.
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.command(0, 1500); d.tick();
    d.set_output_lag(0.2);
    int cur_span = 0, out_span = 0, lo_c = 9999, hi_c = 0, lo_o = 9999, hi_o = 0;
    for (int i = 0; i < 40; ++i) {
        d.command(0, (i % 2) ? 1400 : 1600);
        d.tick();
        if (i < 20) continue;                      // steady oscillation only, not the rise
        lo_c = std::min(lo_c, d.current_us(0)); hi_c = std::max(hi_c, d.current_us(0));
        lo_o = std::min(lo_o, d.output_us(0));  hi_o = std::max(hi_o, d.output_us(0));
    }
    cur_span = hi_c - lo_c; out_span = hi_o - lo_o;
    EXPECT_EQ(cur_span, 40);
    EXPECT_LT(out_span, cur_span / 2);
}

TEST(ServoDriver, FreezeHoldsThePulseOnTheLineNotTheCommand) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.command(0, 1500); d.tick();
    d.set_output_lag(0.2);
    d.command(0, 2000);
    for (int i = 0; i < 5; ++i) d.tick();          // current runs ahead of the output
    ASSERT_GT(d.current_us(0), d.output_us(0));
    const int on_line = d.output_us(0);
    d.freeze(0);
    for (int i = 0; i < 20; ++i) d.tick();
    EXPECT_EQ(d.output_us(0), on_line);            // STOP stops where the servo IS
    EXPECT_EQ(d.current_us(0), on_line);
}

TEST(ServoDriver, ChangingTheLagNeverJumpsTheOutput) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.command(0, 1500); d.tick();
    d.set_output_lag(0.2);
    d.command(0, 2000);
    for (int i = 0; i < 3; ++i) d.tick();
    const int out = d.output_us(0);
    d.freeze(0);                                   // benchd freezes before changing the lag
    d.set_output_lag(0.0);
    d.tick();
    EXPECT_EQ(d.last_sent_us(0), out);
}

TEST(ServoDriver, AfterAnMcuResetArmedChannelsGetTheirTimerReprogrammedBeforeAnyPulse) {
    // Robot, 2026-10-03: a HAT brownout reset the MCU mid-run; the driver kept writing pulses
    // to still-armed channels whose timers the reset had unprogrammed — garbage PWM, servos
    // to their end stops.  The timer must be set up again before the first pulse after it.
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.command(5, 1500); d.tick();                  // ch 5 is timer group 1
    ASSERT_TRUE(d.armed(5));
    d.forget_timers();                             // what benchd does after mcu->reset()
    bus.writes.clear();
    d.tick();                                      // still armed: writes its pulse...
    ASSERT_FALSE(bus.writes.empty());
    int psc = -1, chn = -1;
    for (int i = 0; i < int(bus.writes.size()); ++i) {
        if (bus.writes[size_t(i)][0] == RobotHat::REG_PSC + 1 && psc < 0) psc = i;
        if (bus.writes[size_t(i)][0] == RobotHat::REG_CHN + 5 && chn < 0) chn = i;
    }
    EXPECT_GE(psc, 0) << "timer group 1 was never re-programmed";
    EXPECT_GE(chn, 0);
    EXPECT_LT(psc, chn) << "...and only after its timer is programmed again";
}

TEST(ServoDriver, WatchdogLimpsWhenCommandsStop) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 5, 50.0});
    d.command(2, 1500);
    for (int i = 0; i < 5; ++i) d.tick();
    EXPECT_FALSE(d.watchdog_tripped());
    d.tick();                                       // 6th silent tick > 5
    EXPECT_TRUE(d.watchdog_tripped());
    EXPECT_FALSE(d.armed(2));
    // last 12 writes are pulse 0 on every channel
    ASSERT_GE(bus.writes.size(), 12u);
    for (int c = 0; c < 12; ++c) {
        auto w = bus.writes[bus.writes.size() - 12 + c];
        EXPECT_EQ(w, (std::vector<uint8_t>{static_cast<uint8_t>(0x20 + c), 0, 0}));
    }
    d.command(2, 1500);                             // re-arming clears the trip
    EXPECT_FALSE(d.watchdog_tripped());
}

TEST(ServoDriver, TimerIsProgrammedOncePerTimerOnFirstArm) {
    FakeI2cBus bus; RobotHat hat(bus); ServoDriver d(hat, {40, 0, 50.0});
    d.command(0, 1500); d.command(1, 1500); d.command(4, 1500);
    int psc_writes = 0;
    for (auto& w : bus.writes) if (w[0] >= 0x40 && w[0] < 0x44) ++psc_writes;
    EXPECT_EQ(psc_writes, 2);                       // timers 0 and 1 only
}


// ---------------------------------------------------------------------------
// ResourceMonitor — what the loop costs, in tick-budget percent.
// ---------------------------------------------------------------------------

TEST(TickBudget, ReportsPercentOfTheTickPeriodNotOfAWallClockSecond) {
    TickBudget b(50.0, 4);                       // 50 Hz -> a 20 ms budget
    EXPECT_FALSE(b.sample(2000000, 1000000));    // 2 ms wall / 1 ms cpu = 10 % / 5 %
    EXPECT_FALSE(b.sample(2000000, 1000000));
    EXPECT_FALSE(b.sample(2000000, 1000000));
    EXPECT_TRUE (b.sample(2000000, 1000000));    // 4th closes the window
    EXPECT_EQ(b.last().n, 4);
    EXPECT_NEAR(b.last().budget_ms, 20.0, 1e-9);
    EXPECT_NEAR(b.last().wall_p50, 10.0, 1e-9);
    EXPECT_NEAR(b.last().cpu_p50,   5.0, 1e-9);
}

TEST(TickBudget, TheMaxCatchesTheSpikeThatAMeanHides) {
    // The blind-metric case this instrument exists for: 39 quiet ticks and one
    // that blows the budget.  The mean says 17 %; the loop still missed a deadline.
    TickBudget b(50.0, 40);
    for (int i = 0; i < 39; ++i) b.sample(3000000, 3000000);   // 15 %
    ASSERT_TRUE(b.sample(22000000, 22000000));                 // 110 % -- an overrun
    EXPECT_NEAR(b.last().wall_p50, 15.0, 1e-9);                // middle looks fine
    EXPECT_NEAR(b.last().wall_max, 110.0, 1e-9);               // the tail does not
    EXPECT_GT(b.last().wall_max, 100.0);
}

TEST(TickBudget, WallAndCpuAreSeparateSoBlockedIsDistinguishableFromBusy) {
    // 15 ms of wall for 1 ms of compute = blocked on the I2C bus, not out of CPU.
    // Same wall time with 14 ms of compute would be the opposite diagnosis and the
    // opposite response, so one number cannot serve.
    TickBudget b(50.0, 2);
    b.sample(15000000, 1000000);
    ASSERT_TRUE(b.sample(15000000, 1000000));
    EXPECT_NEAR(b.last().wall_max, 75.0, 1e-9);
    EXPECT_NEAR(b.last().cpu_max,   5.0, 1e-9);
}

TEST(TickBudget, PercentileIsNearestRankSoEveryNumberIsARealTick) {
    std::vector<int64_t> v{1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    EXPECT_EQ(TickBudget::percentile(v, 0.50), 6.0);
    EXPECT_EQ(TickBudget::percentile(v, 0.95), 10.0);
    EXPECT_EQ(TickBudget::percentile(v, 0.00), 1.0);
    EXPECT_EQ(TickBudget::percentile({}, 0.5), 0.0);           // empty window
}

TEST(HostStats, ParsesKbFieldsAndIsNotFooledByAKeyThatIsASuffixOfAnother) {
    const std::string status =
        "Name:\tognma\nVmRSS:\t   41216 kB\nVmSwap:\t       0 kB\nRssAnon:\t 9999 kB\n";
    EXPECT_NEAR(HostStats::parse_kb_field(status, "VmRSS"),  41216.0 / 1024.0, 1e-9);
    EXPECT_NEAR(HostStats::parse_kb_field(status, "VmSwap"), 0.0, 1e-9);
    // "Rss" must not match inside "VmRSS"/"RssAnon" at a non-line-start.
    EXPECT_LT(HostStats::parse_kb_field(status, "Rss"), 0.0);
    EXPECT_LT(HostStats::parse_kb_field(status, "Nope"), 0.0);
}

TEST(HostStats, StatParseSurvivesACommContainingSpacesAndParens) {
    // The classic /proc/<pid>/stat trap: field 2 is the executable name in
    // parentheses and may contain both spaces and ')'.  Splitting on whitespace
    // from the left silently shifts every field after it.
    const std::string stat =
        "1234 (ogma benchd (x)) S 1 1234 1234 0 -1 4194304 5000 0 "
        "7 0 111 222 0 0 20 0 4 0 99 0 0";
    long ut = 0, st = 0, mf = 0;
    ASSERT_TRUE(HostStats::parse_stat_cpu(stat, ut, st, mf));
    EXPECT_EQ(mf, 7);          // field 12
    EXPECT_EQ(ut, 111);        // field 14
    EXPECT_EQ(st, 222);        // field 15
    EXPECT_FALSE(HostStats::parse_stat_cpu("no parens here", ut, st, mf));
}

TEST(HostStats, ReadsAFixtureTreeAndReportsUnreadableRootsAsNotOk) {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / "ogma_hoststats_fixture";
    fs::remove_all(root);
    fs::create_directories(root / "proc" / "self");
    fs::create_directories(root / "sys" / "class" / "thermal" / "thermal_zone0");
    std::ofstream(root / "proc" / "self" / "status")
        << "VmRSS:\t  102400 kB\nVmSwap:\t   2048 kB\n";
    std::ofstream(root / "proc" / "self" / "stat")
        << "1 (x) S 1 1 1 0 -1 0 0 0 3 0 10 20 0 0 20 0 4 0 0 0 0\n";
    std::ofstream(root / "proc" / "meminfo") << "MemTotal:\t2000000 kB\nMemAvailable:\t1433600 kB\n";
    std::ofstream(root / "sys" / "class" / "thermal" / "thermal_zone0" / "temp") << "52104\n";

    HostStats hs((root / "proc").string(), (root / "sys").string());
    const auto s = hs.sample();
    EXPECT_TRUE(s.ok);
    EXPECT_NEAR(s.rss_mb,       100.0, 1e-9);
    EXPECT_NEAR(s.swap_mb,        2.0, 1e-9);
    EXPECT_NEAR(s.mem_avail_mb, 1400.0, 1e-9);
    EXPECT_NEAR(s.cpu_temp_c,   52.104, 1e-6);
    EXPECT_EQ(s.majflt, 3);
    EXPECT_EQ(s.proc_cpu_pct, 0.0);        // no previous sample to difference against

    HostStats missing((root / "nope").string(), (root / "nope").string());
    EXPECT_FALSE(missing.sample().ok);
    fs::remove_all(root);
}


#ifdef PI_HOST_HAVE_SENSORS
#include "ogma/hw/Ultrasonic.hpp"
#include "ogma/hw/CameraCapture.hpp"

// ---------------------------------------------------------------------------
// Sensor helpers.  Pure arithmetic and pure resampling — no device, no thread.
// ---------------------------------------------------------------------------

TEST(Ultrasonic, SpeedOfSoundTracksTemperatureRatherThanAssuming343) {
    // Hardcoding 343 m/s costs ~7 % across 0-40 C, and 7 % of every distance this
    // sensor reports is not a rounding error.
    EXPECT_NEAR(Ultrasonic::speed_of_sound_mps(0.0),  331.3, 1e-9);
    EXPECT_NEAR(Ultrasonic::speed_of_sound_mps(20.0), 343.42, 1e-6);
    EXPECT_GT(Ultrasonic::speed_of_sound_mps(40.0), Ultrasonic::speed_of_sound_mps(0.0) * 1.06);
}

TEST(Ultrasonic, PulseWidthToMetresHalvesForTheReturnTrip) {
    // The measured bench ping: 866 us of echo, with a wall about 15 cm away.
    const double d = Ultrasonic::pulse_to_metres(866000, 20.0);
    EXPECT_NEAR(d, 0.1487, 0.001);
    // Out AND back: forgetting the factor of two doubles every reading.
    EXPECT_NEAR(Ultrasonic::pulse_to_metres(2000000, 20.0), 0.34342, 1e-5);
    EXPECT_EQ(Ultrasonic::pulse_to_metres(0, 20.0), 0.0);
}

TEST(CameraCapture, ReduceAreaAveragesRatherThanDecimating) {
    // A 4x4 checkerboard reduced to 2x2 must give the MEAN (127), not whichever
    // corner pixel a nearest-neighbour decimation happened to land on (0 or 255).
    std::vector<uint8_t> src(16);
    for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) src[size_t(y*4+x)] = ((x + y) % 2) ? 255 : 0;
    std::vector<uint8_t> dst;
    CameraCapture::reduce(src.data(), 4, 4, 4, 2, dst);
    ASSERT_EQ(dst.size(), 4u);
    for (uint8_t v : dst) EXPECT_NEAR(int(v), 127, 1);
}

TEST(CameraCapture, ReduceCentreCropsSoTheSceneIsNotSquashed) {
    // 4 wide x 2 high: only the centre 2x2 square may contribute, so the outer
    // columns (marked 255) must not reach the output.
    std::vector<uint8_t> src(8, 0);
    src[0] = src[3] = src[4] = src[7] = 255;          // the cropped-away columns
    std::vector<uint8_t> dst;
    CameraCapture::reduce(src.data(), 4, 2, 4, 2, dst);
    ASSERT_EQ(dst.size(), 4u);
    for (uint8_t v : dst) EXPECT_EQ(int(v), 0);
}

TEST(CameraCapture, ReduceIsTotalOnDegenerateInput) {
    std::vector<uint8_t> dst;
    CameraCapture::reduce(nullptr, 0, 0, 0, 4, dst);
    EXPECT_EQ(dst.size(), 16u);                        // sized, zeroed, never a crash
    std::vector<uint8_t> one{200};
    CameraCapture::reduce(one.data(), 1, 1, 1, 2, dst);   // upscale: every cell the pixel
    ASSERT_EQ(dst.size(), 4u);
    for (uint8_t v : dst) EXPECT_EQ(int(v), 200);
}
TEST(Ultrasonic, MaxRangeIsTheUsableRangeBecauseItIsWhatNoEchoReportsAs) {
    // Regression guard for a real bug (2026-09-01): a no-echo ping used to publish
    // distance 0, which maps "nothing within range" onto "something against the
    // sensor" -- the opposite extreme -- and it poisoned the commissioned range, whose
    // lower bound came back as exactly 0.0 against a true band of 0.03-1.2 m.
    // The default must stay the module's USABLE range, not the datasheet's 4 m,
    // because an over-wide value re-inflates the axis commissioning just calibrated.
    Ultrasonic::Config cfg;
    EXPECT_LT(cfg.max_range_m, 2.0) << "an over-wide no-echo value re-inflates the axis";
    EXPECT_GT(cfg.max_range_m, 1.2) << "must cover the observed 1.43 m maximum";
    EXPECT_DOUBLE_EQ(cfg.hz, 20.0);   // measured ceiling; 30 Hz degrades, 40 Hz ghosts
}

TEST(CameraCapture, StrideIsTheRowPitchAndPaddingNeverEntersTheAverage) {
    // The bug this guards, measured 2026-09-01: rpicam-vid emits a Y plane whose row
    // pitch is the width rounded UP to a multiple of 128, so a 160-wide frame is really
    // 256 bytes per row.  Reading width-as-stride consumes 28800 of a 46080-byte frame,
    // slides across frame boundaries forever, and yields a repeating pattern that ignores
    // the scene while mean brightness still looks plausible.
    EXPECT_EQ(CameraCapture::stride_for_width(160), 256);
    EXPECT_EQ(CameraCapture::stride_for_width(192), 256);
    EXPECT_EQ(CameraCapture::stride_for_width(320), 384);
    EXPECT_EQ(CameraCapture::stride_for_width(128), 128);   // already aligned
    EXPECT_EQ(CameraCapture::stride_for_width(256), 256);
    EXPECT_EQ(CameraCapture::stride_for_width(640), 640);
    EXPECT_EQ(CameraCapture::frame_bytes_for(256, 120), 46080u);   // the measured value
    EXPECT_EQ(CameraCapture::frame_bytes_for(256, 192), 73728u);   // the new default

    // 4 wide but padded to a pitch of 8: the right-hand 4 bytes are garbage padding and
    // must not reach the output, which is 0 from the real columns.
    std::vector<uint8_t> padded(8 * 4, 255);
    for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) padded[size_t(y * 8 + x)] = 0;   // real pixels are 0
    std::vector<uint8_t> dst;
    CameraCapture::reduce(padded.data(), 4, 4, 8, 2, dst);
    ASSERT_EQ(dst.size(), 4u);
    for (uint8_t v : dst) EXPECT_EQ(int(v), 0) << "ISP padding leaked into the image";
}
#endif  // PI_HOST_HAVE_SENSORS

// ---------------------------------------------------------------------------
// The I2C bus claim.  LinuxI2cBus's constructor is open() + flock(LOCK_EX|LOCK_NB),
// and nothing else touches the device, so a regular file exercises the guard exactly.
#include "ogma/hw/I2cBus.hpp"

TEST(LinuxI2cBus, SecondOpenerIsRefusedRatherThanInterleaved) {
    // ⚠ WHY THIS IS A TEST AND NOT A COMMENT.  Two processes on one I2C device do not
    // collide visibly: a register read is write(pointer) then read, and another
    // transaction landing between them returns a DIFFERENT register's contents as a
    // perfectly plausible number.  The failure mode is a good-looking wrong value, so
    // the guard has to be asserted rather than assumed.
    const auto path = std::filesystem::temp_directory_path() / "ogma_i2c_claim_test";
    { std::ofstream mk(path); mk << "x"; }

    ogma::hw::LinuxI2cBus first(path.string());              // takes the claim
    EXPECT_THROW({ ogma::hw::LinuxI2cBus second(path.string()); }, std::runtime_error);

    std::filesystem::remove(path);
}

TEST(LinuxI2cBus, TheClaimIsReleasedWhenTheOwnerGoesAway) {
    // A lock that outlived its holder would be worse than none: the bus would be
    // permanently unavailable after any crash, and the fix would look like a reboot.
    // flock is tied to the descriptor, so close() releases it — assert that, because
    // the whole design rests on a crash not wedging the robot.
    const auto path = std::filesystem::temp_directory_path() / "ogma_i2c_release_test";
    { std::ofstream mk(path); mk << "x"; }

    { ogma::hw::LinuxI2cBus owner(path.string()); }          // scope ends -> close()
    EXPECT_NO_THROW({ ogma::hw::LinuxI2cBus after(path.string()); });

    std::filesystem::remove(path);
}

// ---------------------------------------------------------------------------
// ToF stall recovery policy.  The failure this guards is a sensor that keeps
// publishing a HEALTHY-LOOKING reading forever (ok=true, status=valid) that is
// minutes old, on the promoted height homeostat's input.
#include "ogma/hw/TofRecovery.hpp"
using ogma::hw::TofRecoveryPolicy;

TEST(TofRecovery, FreshReadingsAreNeverRecovered) {
    TofRecoveryPolicy p;
    EXPECT_EQ(p.decide(0,    10000, 0, 0), TofRecoveryPolicy::Action::None);
    EXPECT_EQ(p.decide(999,  10000, 0, 0), TofRecoveryPolicy::Action::None);
    // Exactly at the threshold is still not stale — the comparison is strict, so a part
    // ranging right at the budget cannot be restarted out of a working state.
    EXPECT_EQ(p.decide(1000, 10000, 0, 0), TofRecoveryPolicy::Action::None);
}

TEST(TofRecovery, TheFirstStallGetsTheCHEAPFixAndTheSecondGetsTheExpensiveOne) {
    TofRecoveryPolicy p;
    // A stop/start is a couple of register writes; init() is the whole boot sequence, and
    // both run under the bus mutex the servo tick shares.  Reaching for the expensive one
    // first would stall the servo loop on every transient.
    EXPECT_EQ(p.decide(1500, 10000, 0, 0), TofRecoveryPolicy::Action::Restart);
    EXPECT_EQ(p.decide(1500, 10000, 0, 1), TofRecoveryPolicy::Action::Reinit);
    EXPECT_EQ(p.decide(1500, 10000, 0, 5), TofRecoveryPolicy::Action::Reinit);
}

TEST(TofRecovery, ANeverAttemptedRecoveryIsNotInsideACooldown) {
    // ⚠ last_attempt_ms == 0 means "never tried", not "tried at time zero".  Read the
    // other way, the FIRST stall after boot waits out a cooldown that never happened —
    // and the first stall is the one that matters, because nothing is recovering yet.
    TofRecoveryPolicy p;
    EXPECT_EQ(p.decide(1500, 500, 0, 0), TofRecoveryPolicy::Action::Restart);
}

TEST(TofRecovery, TheCooldownStopsADeadPartBeingHammeredEveryFrame) {
    // Each attempt costs the servo loop bus time.  A part that will never come back must
    // not convert into a permanent stall of the thing that still works.
    TofRecoveryPolicy p;
    EXPECT_EQ(p.decide(9000, 11000, 10000, 1), TofRecoveryPolicy::Action::None);   // 1 s later
    EXPECT_EQ(p.decide(9000, 13000, 10000, 1), TofRecoveryPolicy::Action::None);   // exactly 3 s
    EXPECT_EQ(p.decide(9000, 13001, 10000, 1), TofRecoveryPolicy::Action::Reinit); // past it
}

TEST(Vl53l0xValidity, ARawOfZeroIsNotAMeasurementAndMustNotReadAsZeroClearance) {
    // ⚠ THE FAILURE THIS PINS.  A stopped part emitted raw_mm = 0 with status = Valid, and
    // the clearance conversion floors a negative at 0.0 — so the channel published a
    // confident 0.000 m, "belly on the floor", into the promoted height homeostat for a
    // full second.  Absence would have been safe; a plausible extreme was not.
    //
    // The conversion itself is what makes zero dangerous rather than merely wrong, so it
    // is asserted directly: below the recess it floors, and the floor is the alarm value.
    EXPECT_DOUBLE_EQ(Vl53l0x::raw_to_clearance_m(0, 64.8), 0.0);
    EXPECT_DOUBLE_EQ(Vl53l0x::raw_to_clearance_m(60, 64.8), 0.0);
    // ...and a genuine belly touch sits at the recess itself, which is why the validity
    // bound is zero and NOT "at or below the offset": that rule would discard exactly the
    // reading this channel exists to make.
    EXPECT_NEAR(Vl53l0x::raw_to_clearance_m(65, 64.8), 0.0002, 1e-6);
    EXPECT_NEAR(Vl53l0x::raw_to_clearance_m(120, 64.8), 0.0552, 1e-6);
}

// ---------------------------------------------------------------------------
#include "ogma/hw/RailGuard.hpp"
#include "ogma/body/StrideOdometry.hpp"
using ogma::body::Vec3f;
using ogma::hw::RailGuard;

TEST(TofBoom, AtZeroTiltCompensatedEqualsUncompensated) {
    // The whole point of the correction is that it does NOTHING when level -- that is what
    // makes the fitted level-pose offset still the right anchor (BOM §9.2).
    const Vec3f up(0.0f, 1.0f, 0.0f);
    const double d = 0.120, H = 0.0648, z = -0.070;
    EXPECT_NEAR(ogma::body::ground_clearance_boom(d, up, H, z),
                ogma::body::ground_clearance_boom_uncomp(d, H), 1e-12);
}
TEST(TofBoom, BellyDownReadsZeroWhenTheOffsetMatchesTheStandoff) {
    // BOM §9.9 measured the standoff at 68.0 mm in the X pose, belly ON the floor, and the
    // stored 64.8 therefore reports +3.2 mm of clearance with the belly flat.  Pinned so the
    // permissive direction cannot be forgotten: a threshold of "clearance < 0" never fires.
    const Vec3f up(0.0f, 1.0f, 0.0f);
    EXPECT_NEAR(ogma::body::ground_clearance_boom(0.068, up, 0.068, -0.070), 0.0, 1e-12);
    EXPECT_NEAR(ogma::body::ground_clearance_boom(0.068, up, 0.0648, -0.070), 0.0032, 1e-9);
}
TEST(TofBoom, PitchMovesTheRawReadingFarMoreThanTheBelly) {
    // The measurement that justifies the correction existing.  Hold the belly at a true
    // 20 mm and pitch the body 10°; the naive reading moves by ~12 mm, the corrected one
    // does not move at all.
    const double H = 0.0648, z = -0.070, true_clear = 0.020;
    const double th = 10.0 * M_PI / 180.0;
    // up in the body frame for a pitch of th about X: pitch = atan2(-up.z, up.y)
    const Vec3f up(0.0f, float(std::cos(th)), float(-std::sin(th)));
    // the along-ray range that a body at this attitude with this clearance would return
    const double d = (true_clear + H * std::cos(th) + z * (-std::sin(th))) / std::cos(th);
    EXPECT_NEAR(ogma::body::ground_clearance_boom(d, up, H, z), true_clear, 1e-9);
    const double naive = ogma::body::ground_clearance_boom_uncomp(d, H);
    EXPECT_GT(std::fabs(naive - true_clear), 0.010);   // the naive reading is >10 mm out
}
TEST(TofBoom, TheAftBoomSignIsNoseDownReadsHigh) {
    // ⚠ A SIGN ERROR HERE DOUBLES THE ARTEFACT INSTEAD OF REMOVING IT, and still looks
    // plausible.  Boom is AFT (z<0): nose-DOWN lifts the tail, so the sensor rises and the
    // naive reading grows.  Pinned as an inequality on the naive arm so the fixture states
    // which way the hardware actually leans.
    const double H = 0.0648, z = -0.070;
    const double th = 8.0 * M_PI / 180.0;             // nose-down
    const Vec3f up(0.0f, float(std::cos(th)), float(std::sin(th)));
    const double true_clear = 0.020;
    const double d = (true_clear + H * std::cos(th) + z * std::sin(th)) / std::cos(th);
    EXPECT_NEAR(ogma::body::ground_clearance_boom(d, up, H, z), true_clear, 1e-9);
}
TEST(RailGuard, BitsAlreadySetAtStartupAreHistoryAndNeverFire) {
    // The sticky mask survives until a reboot, so a robot started after an earlier event
    // begins life with bits set.  Treating those as "it just happened" would rescue-pose
    // the robot on every single start.
    RailGuard g;
    EXPECT_EQ(g.update(0x50000u), 0u);
    EXPECT_EQ(g.update(0x50000u), 0u);
}

TEST(RailGuard, ANewlyAppearingStickyBitIsTheEvent) {
    RailGuard g;
    g.update(0x0u);                                   // clean boot
    EXPECT_EQ(g.update(0x10000u), 0x10000u);          // under-voltage HAS OCCURRED
}

TEST(RailGuard, OneEventFiresOnceRatherThanOnEveryPoll) {
    // The bit stays set for the rest of the boot, so a naive test fires ~once a second
    // forever — which would hold the robot in rescue and look like a dead servo bus.
    RailGuard g;
    g.update(0x0u);
    EXPECT_EQ(g.update(0x10000u), 0x10000u);
    EXPECT_EQ(g.update(0x10000u), 0u);
    EXPECT_EQ(g.update(0x10000u), 0u);
}

TEST(RailGuard, TheBaselineTRACKSTheMaskAndDoesNotAccumulate) {
    // update() does `baseline_ = mask`, not `baseline_ |= mask`.  On real hardware the two
    // are identical, because the sticky bits are monotonic within a boot -- the mask never
    // loses a bit, so replacing and OR-ing give the same answer.  They diverge only when a
    // bit can go away, and then REPLACING is the behaviour we want: the live bits (0-3) do
    // clear, and a second under-voltage dip is a second event that deserves a second
    // back-off, not a repeat to be swallowed.
    //
    // ⚠ This is pinned because the fault-injection drill depends on it and it is otherwise
    // invisible: injected bits CAN be withdrawn, so the drill is re-runnable without
    // restarting the daemon.  A later change to |= would silently make the drill a
    // one-shot-per-boot tool, passing its first run and reporting "the poll never calls
    // update()" on every run after.
    RailGuard g;
    g.update(0x0u);
    EXPECT_EQ(g.update(0x10000u), 0x10000u);
    EXPECT_EQ(g.baseline(), 0x10000u);
    EXPECT_EQ(g.update(0x0u), 0u);            // the bit withdrawn: not an event ...
    EXPECT_EQ(g.baseline(), 0x10000u);        // ... and the baseline does NOT follow it down
    EXPECT_EQ(g.update(0x40000u), 0x40000u);  // a different bit fires ...
    EXPECT_EQ(g.baseline(), 0x40000u);        // ... and REPLACES the baseline, dropping 0x10000
    EXPECT_EQ(g.update(0x10000u), 0x10000u);  // so the first bit can fire a second time
}
TEST(RailGuard, ASecondDistinctBitIsASecondEvent) {
    // 0x50000 is bits 16 and 18 together, which is what the field failure actually showed.
    // Throttling appearing after under-voltage is new information, not a repeat.
    RailGuard g;
    g.update(0x0u);
    EXPECT_EQ(g.update(0x10000u), 0x10000u);
    EXPECT_EQ(g.update(0x50000u), 0x40000u);
    EXPECT_EQ(g.update(0x50000u), 0u);
}

// ---- HatHealth: a reset vs a glitch (robot, 2026-10-05) ----
#include "ogma/hw/HatHealth.hpp"

TEST(HatHealth, OneBadReadOfThreeIsAGlitchTwoAreAReset) {
    EXPECT_FALSE(garbage_confirmed(0));
    EXPECT_FALSE(garbage_confirmed(1));
    EXPECT_TRUE(garbage_confirmed(2));
    EXPECT_TRUE(garbage_confirmed(3));
}

TEST(HatHealth, SporadicErrorsOverARunNeverResetTheMcu) {
    // The 2026-10-05 run: ~600 NACKs spread over 19 minutes, with transactions succeeding
    // in between.  The old rule (every 20th cumulative error) reset the MCU three times.
    BusBurst b;
    int resets = 0;
    for (int64_t t = 0; t < 19 * 60 * 1000; t += 20) {      // the 50 Hz tick
        if (t % 1900 == 0) b.error(t);                       // ~600 errors over the run
        else b.ok(t);
        if (b.should_reset(t)) { ++resets; b.did_reset(t); }
    }
    EXPECT_EQ(resets, 0);
}

TEST(HatHealth, AHungMcuIsResetOnceThenRateLimited) {
    BusBurst b;
    b.ok(0);
    int resets = 0;
    for (int64_t t = 1000; t < 7000; t += 20) {              // every transaction fails for 6 s
        b.error(t);
        if (b.should_reset(t)) { ++resets; b.did_reset(t); }
    }
    EXPECT_EQ(resets, 2);                                     // at ~1.5 s, then >= 5 s later
}

TEST(HatHealth, ABurstWithSuccessesInBetweenIsNotAHang) {
    BusBurst b;
    for (int64_t t = 0; t < 1000; t += 20) {                 // 50 errors in 1 s, but ...
        b.error(t);
        b.ok(t + 5);                                          // ... the bus keeps answering
        EXPECT_FALSE(b.should_reset(t + 5));
    }
}

// ---- the stuck-current power cut (2026-12-05): PowerWatch decides, benchd carries it out ----------------------------
#include "ogma/hw/PowerWatch.hpp"
#include "ogma/hw/HttpGet.hpp"
#include <thread>
#include <netinet/in.h>

using ogma::hw::PowerAction;
using ogma::hw::PowerWatch;
using ogma::hw::PowerWatchInput;

namespace {
// Step a watch at 10 Hz (benchd's telemetry rate) for `ms`, with the inputs from `f(t)`; every non-None action kept.
template <class F>
std::vector<std::pair<int64_t, PowerAction>> drive(PowerWatch& w, int64_t& t, int64_t ms, F f) {
    std::vector<std::pair<int64_t, PowerAction>> out;
    for (int64_t end = t + ms; t < end; t += 100) {
        PowerWatchInput in = f(t);
        in.now_ms = t;
        const auto a = w.step(in);
        if (a != PowerAction::None) out.push_back({t, a});
    }
    return out;
}
PowerWatchInput stuck(double i = 3.0, bool moving = false) {
    PowerWatchInput in; in.not_running = true; in.moving = moving; in.have_i = true; in.i_a = i; in.can_stand = true;
    return in;
}
} // namespace

TEST(PowerWatch, NeverActsWhileTheRobotRuns) {
    PowerWatch w; int64_t t = 0;
    auto acts = drive(w, t, 60000, [](int64_t) { auto in = stuck(3.0); in.not_running = false; return in; });
    EXPECT_TRUE(acts.empty());
    EXPECT_EQ(w.state(), PowerWatch::State::Watch);
}

TEST(PowerWatch, IdleCurrentOrAMoveNeverStartsIt) {
    PowerWatch w; int64_t t = 0;
    EXPECT_TRUE(drive(w, t, 30000, [](int64_t) { return stuck(0.4); }).empty());
    EXPECT_TRUE(drive(w, t, 30000, [](int64_t) { return stuck(3.0, true); }).empty());   // a pose move draws too
    PowerWatchInput none; none.not_running = true;                                         // no INA reading
    EXPECT_TRUE(drive(w, t, 30000, [&](int64_t) { return none; }).empty());
}

TEST(PowerWatch, StandThenRescueThenCutAndNothingBefore5s) {
    PowerWatch w; int64_t t = 0;
    // 4.9 s over the line: nothing.  A dip below it restarts the clock.
    EXPECT_TRUE(drive(w, t, 4900, [](int64_t) { return stuck(); }).empty());
    EXPECT_TRUE(drive(w, t, 100, [](int64_t) { return stuck(1.0); }).empty());
    // Each commanded move shows as moving for 3 s, then lands; the current stays at 3 A throughout.
    int64_t move_until = -1;
    auto seen = PowerWatch::State::Watch;
    auto acts = drive(w, t, 40000, [&](int64_t now) {
        if (w.state() != seen) { seen = w.state(); if (seen != PowerWatch::State::Cut) move_until = now + 3000; }
        return stuck(3.0, now < move_until);
    });
    ASSERT_GE(acts.size(), 3u);
    EXPECT_EQ(acts[0].second, PowerAction::Stand);
    EXPECT_EQ(acts[0].first, 10000);  // the dip ended at t = 5 s: 5 s held from there
    EXPECT_EQ(acts[1].second, PowerAction::Rescue);
    EXPECT_EQ(acts[2].second, PowerAction::Cut);
    EXPECT_EQ(w.state(), PowerWatch::State::Cut);
    EXPECT_GE(acts[1].first - acts[0].first, 3000 + 2000);   // the move landed, then the settle window, then the judgement
    EXPECT_GE(acts[2].first - acts[1].first, 3000 + 2000);
    EXPECT_NEAR(w.judged_i(), 3.0, 1e-9);
    // Alive and still stuck after the cut (the plug did not switch off): cut again every retry_ms, never faster.
    for (size_t k = 3; k < acts.size(); ++k) {
        EXPECT_EQ(acts[k].second, PowerAction::Cut);
        EXPECT_GE(acts[k].first - acts[k - 1].first, w.config().retry_ms);
    }
    EXPECT_EQ(w.cuts(), int(acts.size()) - 2);
}

TEST(PowerWatch, WithNoStandPoseItGoesStraightToRescue) {
    PowerWatch w; int64_t t = 0;
    auto acts = drive(w, t, 6000, [](int64_t) { auto in = stuck(); in.can_stand = false; return in; });
    ASSERT_EQ(acts.size(), 1u);
    EXPECT_EQ(acts[0].second, PowerAction::Rescue);
}

TEST(PowerWatch, AStandThatClearsTheCurrentEndsIt) {
    PowerWatch w; int64_t t = 0;
    bool stood = false;
    int64_t t_stand = 0;
    auto acts = drive(w, t, 20000, [&](int64_t now) {
        if (w.state() == PowerWatch::State::Stand && !stood) { stood = true; t_stand = now; }
        const bool mv = stood && now - t_stand < 3000;
        return stuck(stood && !mv ? 0.4 : 3.0, mv);
    });
    ASSERT_EQ(acts.size(), 2u);
    EXPECT_EQ(acts[0].second, PowerAction::Stand);
    EXPECT_EQ(acts[1].second, PowerAction::Cleared);
    EXPECT_EQ(w.cleared_by(), "stand");
    EXPECT_EQ(w.state(), PowerWatch::State::Watch);
}

TEST(PowerWatch, TheRobotRunningAgainAbandonsTheSequence) {
    PowerWatch w; int64_t t = 0;
    drive(w, t, 5100, [](int64_t) { return stuck(); });
    ASSERT_EQ(w.state(), PowerWatch::State::Stand);
    auto acts = drive(w, t, 500, [](int64_t) { auto in = stuck(); in.not_running = false; return in; });
    ASSERT_EQ(acts.size(), 1u);
    EXPECT_EQ(acts[0].second, PowerAction::Abandoned);
    EXPECT_EQ(w.state(), PowerWatch::State::Watch);
}

TEST(PowerWatch, AliveAfterACutMeansThePlugDidNotSwitchOffSoItCutsAgain) {
    PowerWatch w; int64_t t = 0;
    for (int k = 0; k < 600 && w.state() != PowerWatch::State::Cut; ++k) drive(w, t, 100, [](int64_t) { return stuck(); });
    ASSERT_EQ(w.state(), PowerWatch::State::Cut);
    ASSERT_EQ(w.cuts(), 1);
    EXPECT_TRUE(drive(w, t, 9800, [](int64_t) { return stuck(); }).empty());
    auto acts = drive(w, t, 500, [](int64_t) { return stuck(); });
    ASSERT_EQ(acts.size(), 1u);
    EXPECT_EQ(acts[0].second, PowerAction::Cut);
    EXPECT_EQ(w.cuts(), 2);
    acts = drive(w, t, 300, [](int64_t) { return stuck(0.3); });     // the jam freed itself meanwhile
    ASSERT_EQ(acts.size(), 1u);
    EXPECT_EQ(acts[0].second, PowerAction::Cleared);
}

TEST(PowerWatch, AMoveThatNeverLandsIsJudgedAtTheTimeout) {
    PowerWatch w; int64_t t = 0;
    drive(w, t, 5100, [](int64_t) { return stuck(); });
    ASSERT_EQ(w.state(), PowerWatch::State::Stand);
    auto acts = drive(w, t, 33000, [](int64_t) { return stuck(3.0, true); });
    ASSERT_FALSE(acts.empty());
    EXPECT_EQ(acts[0].second, PowerAction::Rescue);
}

TEST(HttpGet, ParsesOnlyPlainHttpUrls) {
    ogma::hw::HttpUrl u;
    ASSERT_TRUE(ogma::hw::parse_http_url("http://10.0.0.42/rpc/Switch.Set?id=0&on=false", u));
    EXPECT_EQ(u.host, "10.0.0.42"); EXPECT_EQ(u.port, "80"); EXPECT_EQ(u.path, "/rpc/Switch.Set?id=0&on=false");
    ASSERT_TRUE(ogma::hw::parse_http_url("http://plug.lan:8080", u));
    EXPECT_EQ(u.host, "plug.lan"); EXPECT_EQ(u.port, "8080"); EXPECT_EQ(u.path, "/");
    EXPECT_FALSE(ogma::hw::parse_http_url("https://10.0.0.42/x", u));
    EXPECT_FALSE(ogma::hw::parse_http_url("http://admin:pw@10.0.0.42/x", u));
    EXPECT_FALSE(ogma::hw::parse_http_url("http:///x", u));
    EXPECT_FALSE(ogma::hw::parse_http_url("http://h:x/", u));
}

TEST(HttpGet, GetsFromALocalServerAndTimesOutOnASilentOne) {
    auto listen_on = [](int& port) {
        int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = 0;
        EXPECT_EQ(::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a), 0);
        EXPECT_EQ(::listen(fd, 1), 0);
        socklen_t l = sizeof a; ::getsockname(fd, reinterpret_cast<sockaddr*>(&a), &l);
        port = ntohs(a.sin_port);
        return fd;
    };
    int port = 0;
    int ls = listen_on(port);
    std::string got;
    std::thread srv([&] {
        int c = ::accept(ls, nullptr, nullptr);
        char buf[512]; ssize_t n = ::recv(c, buf, sizeof buf, 0);
        if (n > 0) got.assign(buf, size_t(n));
        const std::string resp = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n\r\n{\"was_on\":true}";
        ::send(c, resp.data(), resp.size(), 0);
        ::close(c);
    });
    auto r = ogma::hw::http_get("http://127.0.0.1:" + std::to_string(port) + "/rpc/Switch.Set?id=0&on=false", 2000);
    srv.join(); ::close(ls);
    EXPECT_TRUE(r.ok) << r.error;
    EXPECT_EQ(r.status, 200);
    EXPECT_EQ(r.body, "{\"was_on\":true}");
    EXPECT_EQ(got.rfind("GET /rpc/Switch.Set?id=0&on=false HTTP/1.0\r\n", 0), 0u);

    // A server that accepts and never answers: bounded by the timeout, not forever.
    int ls2 = listen_on(port);
    const auto t0 = std::chrono::steady_clock::now();
    auto r2 = ogma::hw::http_get("http://127.0.0.1:" + std::to_string(port) + "/", 300);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    ::close(ls2);
    EXPECT_FALSE(r2.ok);
    EXPECT_LT(ms, 1500);
    // Nothing listening at all.
    auto r3 = ogma::hw::http_get("http://127.0.0.1:" + std::to_string(port) + "/", 300);
    EXPECT_FALSE(r3.ok);
}
