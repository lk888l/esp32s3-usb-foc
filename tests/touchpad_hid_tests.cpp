#include "touchpad_hid.hpp"
#include <cassert>
#include <map>
#include <set>
#include <vector>

namespace {
using namespace knob::usb::touchpad;

// Parse HID short items independently of the encoder. Offsets are payload bits, not including ID.
struct Globals {
    unsigned page{}, id{}, size{}, count{}, lmin{}, lmax{}, pmin{}, pmax{}, unit{}, exponent{};
};
struct Collection { unsigned usage, type, number; };
struct Field { unsigned usage, flags; Globals g; Collection owner; };
struct Report {
    unsigned tag{}, tlc{}, bits{};
    std::map<unsigned, Field> fields;
    const Field& field(unsigned bit, unsigned usage, unsigned size, unsigned flags = 2) const {
        const auto& f = fields.at(bit);
        assert(f.usage == usage && f.g.size == size && f.flags == flags);
        return f;
    }
};
struct Layout {
    std::vector<unsigned> tlcs;
    std::map<unsigned, Report> reports;
    const Report& report(unsigned id, unsigned tag, unsigned tlc, unsigned bits) const {
        const auto& r = reports.at(id);
        assert(r.tag == tag && r.tlc == tlc && r.bits == bits);
        return r;
    }
};

Layout parse(std::span<const uint8_t> bytes) {
    Layout layout;
    Globals g{};
    std::vector<Globals> saved;
    std::vector<unsigned> usages;
    std::vector<Collection> path;
    unsigned collections = 0;
    for (std::size_t i = 0; i < bytes.size();) {
        const unsigned prefix = bytes[i++], tag = prefix & 0xfc;
        const unsigned n = (prefix & 3) == 3 ? 4 : prefix & 3;
        assert(prefix != 0xfe && i + n <= bytes.size());
        unsigned v = 0;
        for (unsigned j = 0; j < n; ++j) v |= unsigned{bytes[i++]} << (8 * j);
        const unsigned usage = (g.page << 16) | v;
        switch (tag) {
        case 0x04: g.page = v; break;
        case 0x14: g.lmin = v; break;
        case 0x24: g.lmax = v; break;
        case 0x34: g.pmin = v; break;
        case 0x44: g.pmax = v; break;
        case 0x54: g.exponent = v; break;
        case 0x64: g.unit = v; break;
        case 0x74: g.size = v; break;
        case 0x84: assert(v > 0 && v <= 255); g.id = v; break;
        case 0x94: g.count = v; break;
        case 0xa4: saved.push_back(g); break;
        case 0xb4: assert(!saved.empty()); g = saved.back(); saved.pop_back(); break;
        case 0x08: case 0x18: usages.push_back(usage); break; // Usage or Usage Minimum
        case 0x28:
            assert(!usages.empty() && usage >= usages.back());
            while (usages.back() < usage) usages.push_back(usages.back() + 1);
            break;
        case 0xa0:
            assert(usages.size() == 1);
            if (path.empty()) { assert(v == 1); layout.tlcs.push_back(usages[0]); }
            path.push_back({usages[0], v, ++collections});
            break;
        case 0xc0: assert(!path.empty()); path.pop_back(); break;
        case 0x80: case 0xb0: {
            assert(!path.empty() && g.id && g.size && g.count);
            auto& r = layout.reports[g.id];
            if (r.bits == 0) { r.tag = tag; r.tlc = path.front().usage; }
            assert(r.tag == tag && r.tlc == path.front().usage); // No aliases across types or TLCs.
            for (unsigned j = 0; j < g.count; ++j) {
                const auto u = usages.empty() ? 0 : usages[std::min<std::size_t>(j, usages.size() - 1)];
                r.fields.emplace(r.bits, Field{u, v, g, path.back()});
                r.bits += g.size;
            }
            break;
        }
        default: assert(false && "unexpected HID item");
        }
        if ((prefix & 0x0c) == 0) usages.clear();
    }
    assert(path.empty() && saved.empty());
    return layout;
}

void descriptor_layout() {
    constexpr unsigned mouse = 0x010002, pad = 0x0d0005, config = 0x0d000e, finger = 0x0d0022;
    const auto d = parse(report_descriptor);
    assert((d.tlcs == std::vector<unsigned>{mouse, pad, config}));
    assert(d.reports.size() == 7);
    const auto& m = d.report(id::mouse, 0x80, mouse, 40);
    for (unsigned b = 0; b < 3; ++b) m.field(b, 0x090001 + b, 1);
    m.field(8, 0x010030, 8, 6); m.field(16, 0x010031, 8, 6);
    const auto& w = m.field(24, 0x010038, 16, 6);
    assert(w.g.lmin == 0x8001 && w.g.lmax == 32767 && w.g.pmin == 0 && w.g.pmax == 0);
    const auto& mult = d.report(id::wheel_resolution, 0xb0, mouse, 8).field(0, 0x010048, 8);
    assert(w.owner.usage == 0x010038 && w.owner.type == 2 && mult.owner.number == w.owner.number);
    assert(mult.g.lmin == 0 && mult.g.lmax == 1 && mult.g.pmin == 1 && mult.g.pmax == 120);
    assert((knob::usb::wheel_report(-2) == std::array<uint8_t, 5>{0, 0, 0, 0xfe, 0xff}));

    const auto& t = d.report(id::touch, 0x80, pad, 152);
    std::set<unsigned> fingers;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned bit = i * 40;
        const auto& conf = t.field(bit, 0x0d0047, 1);
        const auto& tip = t.field(bit + 1, 0x0d0042, 1);
        const auto& cid = t.field(bit + 2, 0x0d0051, 2);
        t.field(bit + 4, 0, 4, 3);
        const auto& x = t.field(bit + 8, 0x010030, 16);
        const auto& y = t.field(bit + 24, 0x010031, 16);
        assert(conf.owner.usage == finger && conf.owner.type == 2 && fingers.insert(conf.owner.number).second);
        for (const auto* f : {&tip, &cid, &x, &y}) assert(f->owner.number == conf.owner.number);
        for (const auto* f : {&conf, &tip, &cid}) {
            assert(f->g.lmin == 0 && f->g.lmax == (f == &cid ? 2u : 1u));
            assert(f->g.unit == 0 && f->g.exponent == 0 && f->g.pmax == 0);
        }
        assert(x.g.pmax == 400 && y.g.pmax == 252);
        for (const auto* f : {&x, &y}) {
            assert(f->g.lmin == 0 && f->g.lmax == 4095 && f->g.pmin == 0);
            assert(f->g.unit == 0x13 && f->g.exponent == 0x0e && f->g.lmax * 100 >= 300 * f->g.pmax);
        }
    }
    const auto& time = t.field(120, 0x0d0056, 16);
    assert(time.owner.usage == pad && time.g.unit == 0x1001 && time.g.exponent == 0x0c);
    assert(time.g.lmin == 0 && time.g.pmin == 0 && time.g.lmax == 65535 && time.g.pmax == 65535);
    const auto& count = t.field(136, 0x0d0054, 8);
    assert(count.owner.usage == pad && count.g.lmax == 3 && count.g.unit == 0 && count.g.pmax == 0);
    t.field(144, 0x090002, 1); t.field(145, 0x090003, 1); t.field(151, 0, 1, 3);
    const auto& caps = d.report(id::capabilities, 0xb0, pad, 8);
    caps.field(0, 0x0d0055, 4); caps.field(4, 0x0d0059, 4);
    const auto& cert = d.report(id::certification, 0xb0, pad, 2048);
    const auto& blob = cert.field(0, 0xff0000c5, 8);
    assert(blob.g.count == 256 && blob.g.lmin == 0 && blob.g.lmax == 255);
    cert.field(255 * 8, 0xff0000c5, 8);
    const auto& mode = d.report(id::input_mode, 0xb0, config, 8).field(0, 0x0d0052, 8);
    assert(mode.owner.usage == finger && mode.owner.type == 2 && mode.g.lmin == 0 && mode.g.lmax >= 3);
    const auto& sel = d.report(id::selective, 0xb0, config, 8);
    const auto& surface = sel.field(0, 0x0d0057, 1);
    assert(surface.owner.usage == finger && surface.owner.type == 0);
    assert(sel.field(1, 0x0d0058, 1).owner.number == surface.owner.number);
    sel.field(7, 0, 1, 3);
    assert(max_input_wire_size == 1 + t.bits / 8 && max_feature_wire_size == 1 + cert.bits / 8);
}

uint32_t crc32(std::span<const uint8_t> bytes) {
    uint32_t crc = 0xffffffffu;
    for (uint8_t b : bytes) {
        crc ^= b;
        for (unsigned bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
    }
    return ~crc;
}

void feature_transfers() {
    knob::usb::WheelResolution wheel;
    Features f{wheel};
    auto get = [&](uint8_t id) {
        std::array<uint8_t, 2> b{0xaa, 0xbb};
        assert(f.get_feature(id, b) == 1 && b[1] == 0xbb);
        return b[0];
    };
    auto set = [&](uint8_t id, uint8_t value) { return f.set_feature(id, {&value, 1}); };
    assert(get(id::capabilities) == 0x23); // Three contacts, discrete (non-clickable) pad.
    assert(get(id::input_mode) == 0 && get(id::selective) == 3 && get(id::wheel_resolution) == 0);
    assert(set(id::wheel_resolution, 1) && get(id::wheel_resolution) == 1 && wheel.multiplier() == 120);
    assert(!set(id::wheel_resolution, 2) && wheel.multiplier() == 120);
    assert(set(id::input_mode, 3) && f.reporting().mode == Mode::touchpad && get(id::input_mode) == 3);
    assert(!f.set_feature(id::input_mode, {}) && get(id::input_mode) == 3);
    assert(!f.set_feature(id::input_mode, std::array<uint8_t, 2>{id::input_mode, 0})); // No second ID.
    for (uint8_t mode : {0, 1, 2, 10, 255}) {
        assert(set(id::input_mode, 3) && set(id::input_mode, mode) && get(id::input_mode) == 0);
    }
    for (uint8_t mask : {0, 1, 2, 3, 0xfd}) {
        assert(set(id::selective, mask) && get(id::selective) == (mask & 3));
        assert(f.reporting().mouse_wheel_enabled() == ((mask & 1) != 0));
    }
    assert(set(id::input_mode, 3) && !f.reporting().mouse_wheel_enabled());

    std::array<uint8_t, 256> full{};
    assert(f.get_feature(id::certification, full) == 256);
    assert(crc32(full) == 0x0f4e5a27u); // CRC-32 of the Microsoft Learn default, not a signature.
    for (unsigned n : {0, 1, 63, 255, 256, 257}) {
        std::array<uint8_t, 259> guarded;
        guarded.fill(0xaa);
        const auto copied = f.get_feature(id::certification, std::span(guarded).subspan(1, n));
        assert(copied == std::min(n, 256u));
        assert(std::equal(full.begin(), full.begin() + copied, guarded.begin() + 1));
        assert(guarded.front() == 0xaa && guarded[1 + copied] == 0xaa && guarded.back() == 0xaa);
    }
    for (uint8_t id : {id::input_mode, id::selective, id::wheel_resolution, id::capabilities})
        assert(f.get_feature(id, {}) == 0);
    for (uint8_t id : std::array<uint8_t, 4>{0, id::mouse, id::touch, 255}) {
        uint8_t guard = 0xab;
        assert(f.get_feature(id, {&guard, 1}) == 0 && guard == 0xab && !set(id, 1));
    }
    assert(!set(id::capabilities, 1) && !f.set_feature(id::certification, full) && !set(id::certification, 1));
    f.reset();
    assert(get(id::input_mode) == 0 && get(id::selective) == 3 && wheel.multiplier() == 1);
}

void contact_frames() {
    constexpr Reporting pad{Mode::touchpad, surface_switch | button_switch};
    Contacts contacts{};
    contacts[0] = Contact{0x123, 0x456};
    contacts[2] = Contact{0x79a, 0xabc}; // Sparse source IDs; valid slots are contiguous on wire.
    const auto down = input_report(pad, {}, contacts, 0x1234 * 100 + 99);
    const InputReport expected{3, 0x23, 1, 0x56, 4, 11, 0x9a, 7, 0xbc, 10, 0, 0, 0, 0, 0, 0x34, 0x12, 2, 0};
    assert(down && *down == expected);
    contacts[0] = Contact{0x234, 0x345}; contacts[2] = Contact{0x567, 0x678};
    const auto move = input_report(pad, *down, contacts, 6553599);
    assert((move && *move == InputReport{3, 0x34, 2, 0x45, 3, 11, 0x67, 5, 0x78, 6, 0, 0, 0, 0, 0, 0xff, 0xff, 2, 0}));
    const auto up = input_report(pad, *move, {}, 6553600);
    assert((up && *up == InputReport{1, 0x34, 2, 0x45, 3, 9, 0x67, 5, 0x78, 6, 0, 0, 0, 0, 0, 0, 0, 2, 0}));
    assert(!input_report(pad, *up, {}, 6553700)); // Not a stream of lifts or empty frames.
    const auto retry = input_report(pad, *down, {}, 6553600); // Move was NOT submitted.
    assert(retry && (*retry)[1] == 0x23 && (*retry)[6] == 0x9a);

    contacts[1] = Contact{-2, 5000, false};
    const auto three = input_report(pad, *move, contacts, 99, 0xff);
    assert(three && (*three)[17] == 3 && (*three)[18] == 3 && (*three)[15] == 0);
    assert((*three)[5] == 6 && (*three)[6] == 0 && (*three)[7] == 0 && (*three)[8] == 0xff && (*three)[9] == 15);
    assert((*three)[10] == 11);
    contacts[0].reset(); contacts[1].reset();
    const auto mixed = input_report(pad, *three, contacts, 100);
    assert(mixed && (*mixed)[0] == 1 && (*mixed)[5] == 4 && (*mixed)[10] == 11 && (*mixed)[17] == 3);
    const auto one = input_report(pad, *mixed, contacts, 200);
    assert(one && (*one)[0] == 11 && (*one)[17] == 1 && (*one)[15] == 2);
    assert(std::all_of(one->begin() + 5, one->begin() + 15, [](uint8_t b) { return b == 0; }));
}

void scroll_adapter() {
    constexpr Reporting pad{Mode::touchpad, surface_switch | button_switch};
    const auto down = input_report(pad, {}, two_finger_contacts(true, 0x123), 100);
    assert((down && *down == InputReport{3, 0, 6, 0x23, 1, 7, 0, 10, 0x23, 1, 0, 0, 0, 0, 0, 1, 0, 2, 0}));
    const auto up = input_report(pad, *down, two_finger_contacts(false, 0), 200);
    assert((up && *up == InputReport{1, 0, 6, 0x23, 1, 5, 0, 10, 0x23, 1, 0, 0, 0, 0, 0, 2, 0, 2, 0}));
}

void reporting_policy() {
    knob::usb::WheelResolution wheel;
    Features f{wheel};
    Contacts contacts{};
    contacts[0] = Contact{10, 20};
    auto report = [&](const InputReport& last, uint8_t buttons) {
        return input_report(f.reporting(), last, contacts, 500, buttons);
    };
    assert(!report({}, 1)); // Mouse is the power-on default.
    assert(f.set_feature(id::input_mode, std::array<uint8_t, 1>{3}));
    for (uint8_t mask : {3, 2, 1, 0}) {
        assert(f.set_feature(id::selective, {&mask, 1}));
        const auto r = report({}, 1);
        if (!mask) { assert(!r); continue; }
        assert(r && (*r)[17] == (mask & 1) && r->back() == ((mask >> 1) & 1));
        if (mask == 2) {
            assert(std::all_of(r->begin(), r->begin() + 15, [](uint8_t b) { return b == 0; }));
            assert(!report(*r, 1)); // Surface movement alone cannot generate button-only reports.
            const auto released = report(*r, 0);
            assert(released && released->back() == 0 && (*released)[17] == 0);
        }
    }
}
} // namespace

int main() {
    descriptor_layout();
    feature_transfers();
    contact_frames();
    scroll_adapter();
    reporting_policy();
}
