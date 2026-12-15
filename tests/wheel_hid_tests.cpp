#include "wheel_hid.hpp"
#include <cassert>
#include <cstddef>
#include <cstdint>
using namespace knob::usb;
int main() {
    WheelResolution resolution;
    assert(resolution.feature() == 0 && resolution.multiplier() == 1);
    assert(resolution.set(1) && resolution.multiplier() == 120);
    assert(!resolution.set(2) && resolution.multiplier() == 120);
    assert(!resolution.set(255) && resolution.feature() == 1);
    assert(resolution.set(0) && resolution.multiplier() == 1);
    resolution.set(1); resolution.reset(); assert(resolution.multiplier() == 1);
    for (int value : {-32767, -120, -1, 0, 1, 120, 32767}) {
        const auto report = wheel_report(static_cast<int16_t>(value));
        assert(report[0] == 0 && report[1] == 0 && report[2] == 0);
        assert(static_cast<int16_t>(report[3] | (report[4] << 8)) == value);
    }
    // Parse HID short items to verify the actual wire descriptor, not a copy.
    uint32_t size = 0, count = 0, page = 0, usage = 0, physical_min = 0, physical_max = 0;
    uint32_t logical_min = 0, logical_max = 0;
    unsigned input_bits = 0, feature_bits = 0, features = 0, wheels = 0, depth = 0;
    for (size_t i = 0; i < sizeof(wheel_report_descriptor);) {
        const uint8_t prefix = wheel_report_descriptor[i++];
        assert(prefix != 0xfe);
        const unsigned bytes = (prefix & 3) == 3 ? 4 : prefix & 3;
        assert(i + bytes <= sizeof(wheel_report_descriptor));
        uint32_t value = 0;
        for (unsigned j = 0; j < bytes; ++j) value |= uint32_t{wheel_report_descriptor[i++]} << (j * 8);
        switch (prefix & 0xfc) {
        case 0x04: page = value; break;
        case 0x08: usage = value; break;
        case 0x14: logical_min = value; break;
        case 0x24: logical_max = value; break;
        case 0x34: physical_min = value; break;
        case 0x44: physical_max = value; break;
        case 0x74: size = value; break;
        case 0x94: count = value; break;
        case 0xa0: ++depth; break;
        case 0xc0: assert(depth); --depth; break;
        case 0x80:
            input_bits += size * count;
            if (page == 1 && usage == 0x38) {
                ++wheels;
                assert(depth == 3 && size == 16 && count == 1 && value == 6);
                assert(physical_min == 0 && physical_max == 0);
                assert(logical_min == 0x8001 && logical_max == 0x7fff);
            }
            break;
        case 0xb0:
            ++features; feature_bits += size * count;
            assert(page == 1 && usage == 0x48 && depth == 3 && value == 2);
            assert(logical_min == 0 && logical_max == 1 && physical_min == 1 && physical_max == 120);
            break;
        case 0x84: assert(false); // No Report IDs; input and feature use ID 0.
        }
        if ((prefix & 0x0c) == 0) usage = 0;
    }
    assert(depth == 0 && input_bits == 40 && feature_bits == 8 && features == 1 && wheels == 1);
}
