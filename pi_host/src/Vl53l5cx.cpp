#include "ogma/hw/Vl53l5cx.hpp"

#include "vl53l5cx_class.h"     // ST, via third_party/vl53l5cx_shim

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------------------
// ST's platform layer, over I2cBus.  These are the member functions the library leaves to
// the integrator (its own platform.cpp is the Arduino version and is not compiled).
// A bus failure throws through ST's code to the wrapper below; ST's functions hold no
// resources, so that is safe.
// ---------------------------------------------------------------------------------------
namespace {
void check_deadline(TwoWire* w) {
    if (std::chrono::steady_clock::now() > w->deadline)
        throw std::runtime_error("Vl53l5cx: the part did not answer in time");
}
uint8_t addr7(VL53L5CX_Platform* p) { return uint8_t((p->address >> 1) & 0x7F); }
}

uint8_t VL53L5CX::RdByte(VL53L5CX_Platform* p, uint16_t reg, uint8_t* v) { return RdMulti(p, reg, v, 1); }
uint8_t VL53L5CX::WrByte(VL53L5CX_Platform* p, uint16_t reg, uint8_t v)  { return WrMulti(p, reg, &v, 1); }

uint8_t VL53L5CX::WrMulti(VL53L5CX_Platform* p, uint16_t reg, uint8_t* values, uint32_t size) {
    TwoWire* w = p->dev_i2c;
    std::vector<uint8_t> buf;
    for (uint32_t i = 0; i < size;) {
        check_deadline(w);
        const uint32_t n = std::min<uint32_t>(uint32_t(w->chunk), size - i);
        const uint16_t r = uint16_t(reg + i);
        buf.assign({uint8_t(r >> 8), uint8_t(r & 0xFF)});
        buf.insert(buf.end(), values + i, values + i + n);
        w->bus->write(addr7(p), buf);
        i += n;
        if (i < size && w->gap_ms > 0) delay(w->gap_ms);
    }
    return 0;
}

uint8_t VL53L5CX::RdMulti(VL53L5CX_Platform* p, uint16_t reg, uint8_t* values, uint32_t size) {
    TwoWire* w = p->dev_i2c;
    for (uint32_t i = 0; i < size;) {
        check_deadline(w);
        const uint32_t n = std::min<uint32_t>(uint32_t(w->chunk), size - i);
        const uint16_t r = uint16_t(reg + i);
        // The index is re-sent for every chunk, so a chunk never depends on the read
        // pointer surviving another bus user.
        w->bus->write(addr7(p), {uint8_t(r >> 8), uint8_t(r & 0xFF)});
        const auto got = w->bus->read_bytes(addr7(p), n);
        std::memcpy(values + i, got.data(), n);
        i += n;
        if (i < size && w->gap_ms > 0) delay(w->gap_ms);
    }
    return 0;
}

void VL53L5CX::SwapBuffer(uint8_t* buffer, uint16_t size) {
    for (uint32_t i = 0; i < size; i += 4) {
        const uint32_t tmp = (uint32_t(buffer[i]) << 24) | (uint32_t(buffer[i + 1]) << 16)
                           | (uint32_t(buffer[i + 2]) << 8) | uint32_t(buffer[i + 3]);
        std::memcpy(&buffer[i], &tmp, 4);
    }
}

uint8_t VL53L5CX::WaitMs(VL53L5CX_Platform* p, uint32_t ms) {
    check_deadline(p->dev_i2c);
    delay(ms);
    return 0;
}

// ---------------------------------------------------------------------------------------
namespace ogma::hw {

namespace {
// ST's class keeps its device struct protected; this opens the address.
struct StDevice : VL53L5CX {
    explicit StDevice(TwoWire* w) : VL53L5CX(w, -1) {}
    void set_address7(uint8_t a) { p_dev->platform.address = uint16_t(a << 1); }
};
void need(uint8_t status, const char* what) {
    if (status != 0) throw std::runtime_error(std::string("Vl53l5cx: ") + what + " failed, status " + std::to_string(int(status)));
}
}

struct Vl53l5cx::Impl {
    TwoWire  wire;
    StDevice dev{&wire};
    VL53L5CX_ResultsData results{};
    void within(int ms) { wire.deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms); }
};

Vl53l5cx::Vl53l5cx(I2cBus& bus, uint8_t addr) : impl_(std::make_unique<Impl>()) {
    impl_->wire.bus = &bus;
    impl_->dev.set_address7(addr);
}
Vl53l5cx::~Vl53l5cx() = default;

void Vl53l5cx::set_chunk(std::size_t bytes, int gap_ms) {
    impl_->wire.chunk = std::max<std::size_t>(8, bytes);
    impl_->wire.gap_ms = std::max(0, gap_ms);
}

void Vl53l5cx::init() {
    uint8_t alive = 0;
    impl_->within(500);
    need(impl_->dev.vl53l5cx_is_alive(&alive), "identify");
    if (!alive) throw std::runtime_error("Vl53l5cx: id is not F0 02 — wrong part, or not at this address");
    impl_->within(40000);                      // the firmware upload: ~2.5 s at 400 kHz unpaced, ~6 s paced for a shared bus
    need(impl_->dev.vl53l5cx_init(), "init");
}

void Vl53l5cx::start(int hz) {
    impl_->within(3000);
    need(impl_->dev.vl53l5cx_set_resolution(VL53L5CX_RESOLUTION_8X8), "set resolution");
    need(impl_->dev.vl53l5cx_set_ranging_frequency_hz(uint8_t(hz)), "set frequency");
    need(impl_->dev.vl53l5cx_start_ranging(), "start ranging");
}

void Vl53l5cx::stop() {
    impl_->within(3000);
    need(impl_->dev.vl53l5cx_stop_ranging(), "stop ranging");
}

bool Vl53l5cx::read_ready(Frame& out) {
    impl_->within(1000);
    uint8_t ready = 0;
    need(impl_->dev.vl53l5cx_check_data_ready(&ready), "data-ready check");
    if (!ready) return false;
    auto& r = impl_->results;
    need(impl_->dev.vl53l5cx_get_ranging_data(&r), "read-out");
    for (int z = 0; z < ZONES; ++z) {
        out.distance_mm[z] = r.distance_mm[z];
        out.status[z]      = r.target_status[z];
        out.sigma_mm[z]    = r.range_sigma_mm[z];
        out.signal_kcps[z] = r.signal_per_spad[z];
        out.targets[z]     = r.nb_target_detected[z];
        out.valid[z]       = r.nb_target_detected[z] > 0 && (r.target_status[z] == 5 || r.target_status[z] == 9);
    }
    return true;
}

} // namespace ogma::hw
