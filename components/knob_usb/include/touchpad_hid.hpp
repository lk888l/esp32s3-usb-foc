#pragma once

#include "wheel_hid.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace knob::usb::touchpad {

// One HID interface. IDs are distinct even between Input and Feature reports.
namespace id {
inline constexpr uint8_t mouse = 1, wheel_resolution = 2, touch = 3, capabilities = 4,
                         certification = 5, input_mode = 6, selective = 7;
}

inline constexpr uint8_t max_contacts = 3;
// Virtual 101.6 x 64.008 mm surface, origin at top left: approximately 64 logical Y units/mm.
inline constexpr uint16_t xy_max = 4095, width_centi_inches = 400, height_centi_inches = 252;
inline constexpr uint8_t button_type = 2; // Non-clickable surface; optional discrete buttons 2/3.
inline constexpr uint8_t surface_switch = 1, button_switch = 2;
inline constexpr std::size_t contact_bytes = 5;
inline constexpr std::size_t max_input_payload_size = max_contacts * contact_bytes + 4;
inline constexpr std::size_t max_feature_payload_size = 256;
// The interrupt IN endpoint needs only max_input_wire_size. In the pinned TinyUSB driver
// CFG_TUD_HID_EP_BUFSIZE also bounds the *control* buffer, so build it with >= max_feature_wire_size.
inline constexpr std::size_t max_input_wire_size = 1 + max_input_payload_size;
inline constexpr std::size_t max_feature_wire_size = 1 + max_feature_payload_size;
static_assert(max_contacts >= 3 && max_contacts <= 4); // Two bits for Contact Identifier.

namespace detail {
constexpr uint8_t lo(uint16_t v) { return static_cast<uint8_t>(v); }
constexpr uint8_t hi(uint16_t v) { return static_cast<uint8_t>(v >> 8); }

// https://learn.microsoft.com/windows-hardware/design/component-guidelines/touchpad-sample-report-descriptors
inline constexpr uint8_t pad_header[] = {0x05, 0x0d, 0x09, 0x05, 0xa1, 0x01, 0x85, id::touch};
inline constexpr uint8_t finger[] = {
    0x05, 0x0d, 0x09, 0x22, 0xa1, 0x02,       // Digitizers / Finger, Logical collection
    0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02,
    0x09, 0x47, 0x09, 0x42, 0x81, 0x02,       // Confidence, Tip Switch
    0x25, max_contacts - 1, 0x75, 0x02, 0x95, 0x01, 0x09, 0x51, 0x81, 0x02, // ID
    0x75, 0x04, 0x81, 0x03,                   // Constant high nibble
    0xa4,                                     // Scope the coordinate units and physical extents.
    0x05, 0x01, 0x26, lo(xy_max), hi(xy_max), 0x35, 0x00,
    0x55, 0x0e, 0x65, 0x13, 0x75, 0x10,       // 10^-2 inch, unsigned 16-bit absolute axes
    0x46, lo(width_centi_inches), hi(width_centi_inches), 0x09, 0x30, 0x81, 0x02,
    0x46, lo(height_centi_inches), hi(height_centi_inches), 0x09, 0x31, 0x81, 0x02,
    0xb4, 0xc0,
};
inline constexpr uint8_t pad_tail_and_config[] = {
    0xa4, 0x09, 0x56,                         // Scan Time, scoped to 10^-4 seconds
    0x55, 0x0c, 0x66, 0x01, 0x10, 0x27, 0xff, 0xff, 0x00, 0x00,
    0x47, 0xff, 0xff, 0x00, 0x00, 0x75, 0x10, 0x95, 0x01, 0x81, 0x02, 0xb4,
    0x09, 0x54, 0x25, max_contacts, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02, // Contact Count
    0x05, 0x09, 0x09, 0x02, 0x09, 0x03, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0x81, 0x02,
    0x95, 0x06, 0x81, 0x03,                   // Discrete primary/secondary, six padding bits
    0x05, 0x0d, 0x85, id::capabilities, 0x09, 0x55, 0x09, 0x59, // Contact Count Maximum, Pad Type
    0x25, 0x0f, 0x75, 0x04, 0x95, 0x02, 0xb1, 0x02,
    0x06, 0x00, 0xff, 0x85, id::certification, 0x09, 0xc5,      // FF00:C5, unsegmented PTPHQA
    0x26, 0xff, 0x00, 0x75, 0x08, 0x96, 0x00, 0x01, 0xb1, 0x02, 0xc0,

    0x05, 0x0d, 0x09, 0x0e, 0xa1, 0x01,       // Digitizers / Device Configuration TLC
    0x85, id::input_mode, 0x09, 0x22, 0xa1, 0x02, 0x09, 0x52, // Finger (Logical) / Input Mode
    0x15, 0x00, 0x25, 0x0a, 0x75, 0x08, 0x95, 0x01, 0xb1, 0x02, 0xc0,
    0x09, 0x22, 0xa1, 0x00, 0x85, id::selective,             // Finger (Physical)
    0x09, 0x57, 0x09, 0x58, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0xb1, 0x02, // Surface, Button
    0x95, 0x06, 0xb1, 0x03, 0xc0, 0xc0,
};

consteval auto make_descriptor() {
    constexpr std::span mouse{wheel_report_descriptor};
    std::array<uint8_t, mouse.size() + 6 + sizeof(pad_header) + max_contacts * sizeof(finger) +
                            sizeof(pad_tail_and_config)> result{};
    auto out = result.begin();
    auto append = [&](std::span<const uint8_t> part) { out = std::copy(part.begin(), part.end(), out); };
    auto number = [&](uint8_t value) { *out++ = 0x85; *out++ = value; };
    // Copy whole short items. Number the mouse TLC; change ID only around its multiplier Feature.
    for (std::size_t i = 0; i < mouse.size();) {
        const uint8_t prefix = mouse[i];
        const unsigned size_code = prefix & 3;
        const auto item = mouse.subspan(i, 1 + (size_code == 3 ? 4 : size_code));
        if (prefix == 0xb1) number(id::wheel_resolution);
        append(item);
        if (prefix == 0xb1 || (prefix == 0xa1 && item[1] == 0x01)) number(id::mouse);
        i += item.size();
    }
    append(pad_header);
    for (unsigned i = 0; i < max_contacts; ++i) append(finger);
    append(pad_tail_and_config);
    return result;
}

// Microsoft's *default* Device Certification Status, not a device-specific signed certificate.
// https://learn.microsoft.com/windows-hardware/design/component-guidelines/touchpad-windows-precision-touchpad-collection#device-certification-status-feature-report
inline constexpr uint8_t default_certification[] = {
    0xfc, 0x28, 0xfe, 0x84, 0x40, 0xcb, 0x9a, 0x87, 0x0d, 0xbe, 0x57, 0x3c, 0xb6, 0x70, 0x09, 0x88,
    0x07, 0x97, 0x2d, 0x2b, 0xe3, 0x38, 0x34, 0xb6, 0x6c, 0xed, 0xb0, 0xf7, 0xe5, 0x9c, 0xf6, 0xc2,
    0x2e, 0x84, 0x1b, 0xe8, 0xb4, 0x51, 0x78, 0x43, 0x1f, 0x28, 0x4b, 0x7c, 0x2d, 0x53, 0xaf, 0xfc,
    0x47, 0x70, 0x1b, 0x59, 0x6f, 0x74, 0x43, 0xc4, 0xf3, 0x47, 0x18, 0x53, 0x1a, 0xa2, 0xa1, 0x71,
    0xc7, 0x95, 0x0e, 0x31, 0x55, 0x21, 0xd3, 0xb5, 0x1e, 0xe9, 0x0c, 0xba, 0xec, 0xb8, 0x89, 0x19,
    0x3e, 0xb3, 0xaf, 0x75, 0x81, 0x9d, 0x53, 0xb9, 0x41, 0x57, 0xf4, 0x6d, 0x39, 0x25, 0x29, 0x7c,
    0x87, 0xd9, 0xb4, 0x98, 0x45, 0x7d, 0xa7, 0x26, 0x9c, 0x65, 0x3b, 0x85, 0x68, 0x89, 0xd7, 0x3b,
    0xbd, 0xff, 0x14, 0x67, 0xf2, 0x2b, 0xf0, 0x2a, 0x41, 0x54, 0xf0, 0xfd, 0x2c, 0x66, 0x7c, 0xf8,
    0xc0, 0x8f, 0x33, 0x13, 0x03, 0xf1, 0xd3, 0xc1, 0x0b, 0x89, 0xd9, 0x1b, 0x62, 0xcd, 0x51, 0xb7,
    0x80, 0xb8, 0xaf, 0x3a, 0x10, 0xc1, 0x8a, 0x5b, 0xe8, 0x8a, 0x56, 0xf0, 0x8c, 0xaa, 0xfa, 0x35,
    0xe9, 0x42, 0xc4, 0xd8, 0x55, 0xc3, 0x38, 0xcc, 0x2b, 0x53, 0x5c, 0x69, 0x52, 0xd5, 0xc8, 0x73,
    0x02, 0x38, 0x7c, 0x73, 0xb6, 0x41, 0xe7, 0xff, 0x05, 0xd8, 0x2b, 0x79, 0x9a, 0xe2, 0x34, 0x60,
    0x8f, 0xa3, 0x32, 0x1f, 0x09, 0x78, 0x62, 0xbc, 0x80, 0xe3, 0x0f, 0xbd, 0x65, 0x20, 0x08, 0x13,
    0xc1, 0xe2, 0xee, 0x53, 0x2d, 0x86, 0x7e, 0xa7, 0x5a, 0xc5, 0xd3, 0x7d, 0x98, 0xbe, 0x31, 0x48,
    0x1f, 0xfb, 0xda, 0xaf, 0xa2, 0xa8, 0x6a, 0x89, 0xd6, 0xbf, 0xf2, 0xd3, 0x32, 0x2a, 0x9a, 0xe4,
    0xcf, 0x17, 0xb7, 0xb8, 0xf4, 0xe1, 0x33, 0x08, 0x24, 0x8b, 0xc4, 0x43, 0xa5, 0xe5, 0x24, 0xc2,
};
static_assert(sizeof(default_certification) == max_feature_payload_size);
} // namespace detail

inline constexpr auto report_descriptor = detail::make_descriptor();
enum class Mode : uint8_t { mouse = 0, touchpad = 3 };
struct Reporting {
    Mode mode = Mode::mouse;
    uint8_t switches = surface_switch | button_switch;
    constexpr bool mouse_wheel_enabled() const { return mode == Mode::mouse && (switches & surface_switch); }
};

// Serialize feature callbacks, host reset and report scheduling at the integration boundary.
// TinyUSB instance 0, FEATURE type only: pass the callback buffer, *not* an ID-prefixed packet.
class Features {
public:
    explicit Features(WheelResolution& wheel) : wheel_(wheel) {}
    Reporting reporting() const { return reporting_; }
    void reset() { reporting_ = {}; wheel_.reset(); }

    // GET returns a payload prefix bounded by wLength and the descriptor, including for short reads.
    uint16_t get_feature(uint8_t report_id, std::span<uint8_t> out) const {
        if (out.empty()) return 0;
        switch (report_id) {
        case id::wheel_resolution: out[0] = wheel_.feature(); break;
        case id::capabilities: out[0] = (button_type << 4) | max_contacts; break;
        case id::input_mode: out[0] = static_cast<uint8_t>(reporting_.mode); break;
        case id::selective: out[0] = reporting_.switches; break;
        case id::certification: {
            const auto n = std::min(out.size(), sizeof(detail::default_certification));
            std::copy_n(detail::default_certification, n, out.begin());
            return static_cast<uint16_t>(n);
        }
        default: return 0;
        }
        return 1;
    }

    bool set_feature(uint8_t report_id, std::span<const uint8_t> payload) {
        if (payload.size() != 1) return false;
        switch (report_id) {
        case id::wheel_resolution: return wheel_.set(payload[0]);
        case id::input_mode:
            // The Configuration Collection spec maps unknown host modes to mouse, not to the old mode.
            reporting_.mode = payload[0] == 3 ? Mode::touchpad : Mode::mouse;
            return true;
        case id::selective:
            reporting_.switches = payload[0] & (surface_switch | button_switch); // Ignore constant padding.
            return true;
        default: return false;
        }
    }
private:
    WheelResolution& wheel_;
    Reporting reporting_{};
};

struct Contact { int x, y; bool confident = true; };
// Index is a stable contact ID, not a packet offset. Don't reuse it until its UP has been sent.
using Contacts = std::array<std::optional<Contact>, max_contacts>;
// A vertical scroll has stable IDs 0/1, centered ~25.4 mm apart. Ignore the proposed Y on lift.
constexpr Contacts two_finger_contacts(bool down, int y) {
    return down ? Contacts{Contact{1536, y}, Contact{2560, y}} : Contacts{};
}
using InputReport = std::array<uint8_t, max_input_payload_size>; // payload only
constexpr uint16_t scan_time(uint64_t timestamp_us) { return static_cast<uint16_t>(timestamp_us / 100); }

// Start with last_sent = {}; replace it only after tud_hid_report(id::touch, ...) accepts a report.
// Empty contacts release every previously-down ID in ONE frame. On a mode change use the old
// policy for this final all-UP, then wait for physical lift before reporting via the new TLC.
// buttons: bit 0 = discrete primary, bit 1 = discrete secondary; leave 0 for scroll gestures.
[[nodiscard]] constexpr std::optional<InputReport> input_report(Reporting policy, const InputReport& last_sent,
        const Contacts& contacts, uint64_t timestamp_us, uint8_t buttons = 0) {
    if (policy.mode != Mode::touchpad || !(policy.switches & (surface_switch | button_switch))) return {};
    constexpr std::size_t time_at = max_contacts * contact_bytes, count_at = time_at + 2;
    constexpr uint8_t tip = 0x02;
    InputReport result{};
    uint8_t count = 0;
    if (policy.switches & surface_switch) {
        for (uint8_t id = 0; id < max_contacts; ++id) {
            auto* dst = result.data() + count * contact_bytes;
            if (const auto& point = contacts[id]) {
                const auto x = static_cast<uint16_t>(std::clamp(point->x, 0, int{xy_max}));
                const auto y = static_cast<uint16_t>(std::clamp(point->y, 0, int{xy_max}));
                dst[0] = static_cast<uint8_t>((id << 2) | tip | (point->confident ? 1 : 0));
                dst[1] = detail::lo(x); dst[2] = detail::hi(x);
                dst[3] = detail::lo(y); dst[4] = detail::hi(y);
                ++count;
            } else {
                for (unsigned slot = 0; slot < max_contacts && slot < last_sent[count_at]; ++slot) {
                    const auto* old = last_sent.data() + slot * contact_bytes;
                    if (!(old[0] & tip) || (old[0] >> 2) != id) continue;
                    std::copy_n(old, contact_bytes, dst); // Never lift at an unsent or recentered position.
                    dst[0] &= static_cast<uint8_t>(~tip);
                    ++count;
                    break;
                }
            }
        }
    }
    result.back() = (policy.switches & button_switch) ? (buttons & 3) : 0;
    if (!count && (!(policy.switches & button_switch) || result.back() == last_sent.back())) return {};
    const auto t = scan_time(timestamp_us);
    result[time_at] = detail::lo(t); result[time_at + 1] = detail::hi(t);
    result[count_at] = count; // Includes lifts, not just tips that are down.
    return result;
}
} // namespace knob::usb::touchpad
