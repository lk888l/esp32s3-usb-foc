#include "scroll_output.hpp"
#include <cassert>
#include <vector>

namespace {
using namespace knob::usb;
namespace tp = touchpad;
struct Report { uint8_t id; std::vector<uint8_t> bytes; };
struct Rig {
    ScrollOutput out;
    int64_t now = 1'000;
    float angle = 0;
    bool accept = true, writable = true, allow = true;
    std::vector<Report> log;
    void feature(uint8_t id, uint8_t v) { out.set_feature(id, {&v, 1}); }
    void mode(uint8_t v) { feature(tp::id::input_mode, v); }
    bool step(float move = 0, int64_t age = 0) {
        now += 1'000; angle = std::remainder(angle + move, WheelTracker::tau);
        return out.poll(angle, now - age, now, allow, writable, [&](uint8_t id, std::span<const uint8_t> data) {
            if (accept) log.push_back({id, {data.begin(), data.end()}});
            return accept;
        });
    }
    void turn(int n, float move) { while (n-- > 0) step(move); }
    bool down() const { return !log.empty() && log.back().id == tp::id::touch && (log.back().bytes[0] & 2); }
    void contact() { turn(100, .006f); assert(down()); }
};

void real_encoder_mapping() {
    for (float gain : {.25f, 1.f, 3.f}) {
        Rig r; r.mode(3); assert(r.out.set_gain(gain));
        assert(r.out.mouse_multiplier() == 1); // PTP distance is independent of mouhid negotiation.
        r.step();
        r.turn(2048, WheelTracker::tau / 2048); r.turn(220, 0);
        const auto distance = r.out.steps();
        assert(std::abs(static_cast<int>(distance) - 4320 * gain) < 5);
        assert(!r.down() && r.log.size() == r.out.reports());
        bool tips = false;
        int last_y = 0, traveled = 0;
        for (auto& [id, p] : r.log) {
            assert(id == tp::id::touch && p.size() == 19 && p[17] == 2 && p[18] == 0);
            assert((p[0] >> 2) == 0 && (p[5] >> 2) == 1 && (p[0] & 3) == (p[5] & 3));
            assert(p[1] == 0 && p[2] == 6 && p[6] == 0 && p[7] == 10);
            assert(p[3] == p[8] && p[4] == p[9]);
            const int y = p[3] + 256 * p[4];
            if (p[0] & 2) {
                if (tips) { assert(y >= last_y); traveled += y - last_y; }
                tips = true;
            } else { assert(tips && y == last_y); tips = false; }
            last_y = y;
        }
        assert(!tips && traveled == static_cast<int>(distance));
        const auto stopped = r.log.size();
        r.turn(300, 0); assert(r.out.reports() == stopped && r.out.steps() == distance);
    }
}

void mode_switch_and_backpressure() {
    Rig r; r.mode(3); r.contact();
    auto prev = r.log.back(); const auto count = r.out.reports();
    r.accept = false; r.mode(0); r.feature(tp::id::wheel_resolution, 1);
    r.turn(50, .006f); assert(r.out.reports() == count);
    r.accept = true; r.step(); assert(r.out.reports() == count + 1);
    const auto up = r.log.back();
    assert(up.id == tp::id::touch && !(up.bytes[0] & 2) && up.bytes[3] == prev.bytes[3] && up.bytes[4] == prev.bytes[4]);
    r.turn(100, 0); assert(r.out.reports() == count + 1); // Do not replay a stalled turn.
    r.turn(100, -.006f);
    for (size_t i = count + 1; i < r.log.size(); ++i) {
        const auto& [id, p] = r.log[i];
        assert(id == tp::id::mouse && p.size() == 5 && !p[0] && !p[1] && !p[2] && (p[4] & 0x80));
    }
    assert(r.out.reports() > count + 1);
}

void interruptions() {
    for (int why = 0; why < 6; ++why) {
        Rig r; r.mode(3); r.contact(); const auto n = r.out.reports();
        if (why == 0) { r.allow = false; assert(!r.step()); }
        if (why == 1) { assert(r.out.set_gain(2)); r.step(); }
        if (why == 2) { assert(!r.step(0, WheelTracker::maximum_gap_us + 1)); }
        if (why == 3) { r.step(2); } // Rejected encoder jump
        if (why == 4) { r.writable = false; r.turn(40, .006f); r.writable = true; r.step(); }
        if (why == 5) { r.feature(tp::id::selective, 0); r.turn(90, .02f); assert(r.out.reports() == n);
                        r.feature(tp::id::selective, 1); r.step(); }
        assert(r.out.reports() == n + 1 && !r.down());
        assert(r.log.back().id == tp::id::touch && !(r.log.back().bytes[5] & 2));
        r.allow = true; r.turn(150, 0); assert(r.out.reports() == n + 1);
    }
    Rig r; r.mode(3); r.contact(); const auto n = r.out.reports();
    assert(!r.out.set_gain(11) && r.out.set_gain(1)); r.mode(3); r.feature(tp::id::wheel_resolution, 1);
    r.turn(10, .006f); assert(r.out.reports() > n && r.down());
    r.out.reset_host(); const auto after_reset = r.out.reports();
    assert(!r.out.touchpad_mode() && r.out.surface_enabled() && r.out.mouse_multiplier() == 1);
    r.turn(100, 0); assert(r.out.reports() == after_reset); // No ghost lift to a new host.
}
}
int main() { real_encoder_mapping(); mode_switch_and_backpressure(); interruptions(); }
