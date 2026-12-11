#include "ogma/hw/TofPair.hpp"

#include <chrono>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/gpio.h>

namespace ogma::hw {

namespace {
void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
// The 8x8 uses 16-bit register indices; 0x7FFF selects the register page.
void wr16(I2cBus& bus, uint8_t addr, uint16_t reg, uint8_t v) {
    bus.write(addr, {uint8_t(reg >> 8), uint8_t(reg & 0xFF), v});
}
}

const char* TofPair::name(Outcome o) {
    switch (o) {
        case Outcome::AlreadySplit:     return "already_split";
        case Outcome::Split:            return "split";
        case Outcome::No8x8:            return "no_8x8";
        case Outcome::XshutIneffective: return "xshut_ineffective";
        case Outcome::Failed:           return "failed";
    }
    return "?";
}

bool TofPair::is_8x8(I2cBus& bus, uint8_t addr) {
    try {
        wr16(bus, addr, 0x7FFF, 0x00);
        bus.write(addr, {0x00, 0x00});
        const auto id = bus.read_bytes(addr, 2);
        wr16(bus, addr, 0x7FFF, 0x02);
        return id.size() == 2 && id[0] == ID_8X8 && id[1] == REV_8X8;
    } catch (const std::exception&) {
        return false;
    }
}

TofPair::Result TofPair::split(I2cBus& bus, const std::function<void(bool)>& xshut, uint8_t addr_8x8) {
    Result r;
    auto release = [&] { try { xshut(true); } catch (const std::exception&) {} sleep_ms(3); };
    try {
        if (is_8x8(bus, addr_8x8)) {
            xshut(true);
            r.outcome = Outcome::AlreadySplit;
            return r;
        }
        xshut(false);
        r.belly_was_reset = true;
        sleep_ms(5);
        // Who is left at 0x29?  Ask the VL53L0X's question first: it is a one-byte index,
        // harmless to either part, and a 16-bit write to a live VL53L0X is not.
        uint8_t c0 = 0;
        bool answered = true;
        try { bus.write(ADDR_POWER_ON, {0xC0}); c0 = bus.read_byte(ADDR_POWER_ON); }
        catch (const std::exception&) { answered = false; }
        if (!answered) {
            release();
            r.outcome = Outcome::No8x8;
            return r;
        }
        if (c0 == 0xEE) {
            release();
            r.outcome = Outcome::XshutIneffective;
            r.detail = "the VL53L0X still answers at 0x29 with XSHUT low";
            return r;
        }
        if (!is_8x8(bus, ADDR_POWER_ON)) {
            release();
            r.detail = "a device at 0x29 is neither the VL53L0X nor the 8x8";
            return r;
        }
        wr16(bus, ADDR_POWER_ON, 0x7FFF, 0x00);
        wr16(bus, ADDR_POWER_ON, 0x0004, addr_8x8);     // the 7-bit address
        wr16(bus, addr_8x8, 0x7FFF, 0x02);
        const bool moved = is_8x8(bus, addr_8x8);
        release();
        r.outcome = moved ? Outcome::Split : Outcome::Failed;
        if (!moved) r.detail = "the 8x8 did not answer at its new address";
        return r;
    } catch (const std::exception& e) {
        release();
        r.outcome = Outcome::Failed;
        r.detail = e.what();
        return r;
    }
}

GpioOut::GpioOut(unsigned line, bool initial_high, const std::string& consumer, const std::string& chip) {
    int cfd = ::open(chip.c_str(), O_RDONLY | O_CLOEXEC);
    if (cfd < 0) throw std::runtime_error("GpioOut: open " + chip + ": " + std::strerror(errno));
    gpio_v2_line_request req{};
    req.offsets[0] = line; req.num_lines = 1;
    std::strncpy(req.consumer, consumer.c_str(), sizeof(req.consumer) - 1);
    req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
    req.config.num_attrs = 1;
    req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
    req.config.attrs[0].attr.values = initial_high ? 1 : 0;
    req.config.attrs[0].mask = 1;
    if (::ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &req) < 0) {
        const int e = errno; ::close(cfd);
        throw std::runtime_error(std::string("GpioOut: request line: ") + std::strerror(e));
    }
    ::close(cfd);
    fd_ = req.fd;
}

GpioOut::~GpioOut() {
    // Leave the line high: a part held in shutdown by a daemon that has exited is a
    // sensor missing for no visible reason.
    if (fd_ >= 0) { try { set(true); } catch (const std::exception&) {} ::close(fd_); }
}

void GpioOut::set(bool high) {
    gpio_v2_line_values v{}; v.mask = 1; v.bits = high ? 1 : 0;
    if (::ioctl(fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &v) < 0)
        throw std::runtime_error(std::string("GpioOut: set: ") + std::strerror(errno));
}

} // namespace ogma::hw
