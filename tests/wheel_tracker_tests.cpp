#include "wheel_tracker.hpp"
#include <cassert>
#include <cmath>
#include <limits>
using knob::usb::WheelTracker;
using knob::usb::wheel_high_resolution;
namespace {
struct Rig {
    WheelTracker wheel;
    int64_t time = 1000;
    float angle = 0;
    int total = 0, reports = 0, peak = 0;
    explicit Rig(float gain = 1, uint16_t multiplier = 1) {
        assert(wheel.configure(gain, multiplier));
        wheel.update(angle, time, true);
    }
    void sample(float position, int64_t dt = 1000, bool consume = true) {
        angle = position; time += dt;
        wheel.update(std::remainder(angle, wheel.tau), time, true);
        if (consume) drain();
    }
    void drain() {
        const auto ticks = wheel.pending();
        total += ticks; reports += ticks != 0; peak = std::max(peak, std::abs(static_cast<int>(ticks)));
        wheel.sent(ticks);
    }
    void settle() { for (int i = 0; i < 160; ++i) sample(angle); }
};
}
int main() {
    // Legacy fallback is the same distance, not 120x faster on old hosts.
    for (const uint16_t resolution : {uint16_t{1}, wheel_high_resolution}) {
        for (float gain : {.1f, .25f, 1.f, 2.f, 10.f}) {
            Rig r(gain, resolution);
            for (int i = 1; i <= 3600; ++i) r.sample(r.wheel.tau * i / 3600);
            r.settle();
            const int expected = static_cast<int>(std::round(36 * gain * resolution));
            const int tolerance = static_cast<int>(std::ceil(r.wheel.deadband_radians / r.wheel.step_radians * gain * resolution)) + 1;
            assert(std::abs(r.total - expected) <= tolerance);
            const int forward = r.total;
            for (int i = 3599; i >= 0; --i) r.sample(r.wheel.tau * i / 3600);
            r.settle();
            assert(std::abs(r.total) <= tolerance);
            assert(std::abs((r.total - forward) + expected) <= 2 * tolerance);
        }
    }
    // A normal, slow 10-degree movement produces many sub-notch reports.
    Rig smooth(1, wheel_high_resolution);
    for (int i = 1; i <= 200; ++i) smooth.sample(smooth.wheel.step_radians * i / 200);
    smooth.settle();
    assert(smooth.total == 120 && smooth.reports >= 100 && smooth.peak <= 2);
    const int stopped = smooth.reports;
    for (int i = 0; i < 1000; ++i) smooth.sample(smooth.angle);
    assert(smooth.reports == stopped);

    // Sub-encoder-step noise must not cause scrolling, even at maximum gain.
    Rig noise(10, wheel_high_resolution);
    for (int i = 0; i < 10000; ++i) noise.sample(i % 2 ? .00038f : -.00038f);
    assert(noise.total == 0 && noise.reports == 0);

    // Fractional low-resolution travel is retained with Schmitt hysteresis.
    Rig legacy;
    legacy.sample(.54f * legacy.wheel.step_radians); legacy.settle(); assert(legacy.total == 0);
    legacy.sample(.56f * legacy.wheel.step_radians); legacy.settle(); assert(legacy.total == 1);
    for (int i = 0; i < 100; ++i) {
        legacy.sample(.54f * legacy.wheel.step_radians);
        legacy.sample(.56f * legacy.wheel.step_radians);
    }
    assert(legacy.reports == 1);
    legacy.sample(.44f * legacy.wheel.step_radians); legacy.settle(); assert(legacy.total == 0);

    // Duplicate samples never advance the filter or create displacement.
    Rig repeated(1, wheel_high_resolution);
    repeated.sample(.1f);
    for (int i = 0; i < 100; ++i) repeated.wheel.update(.1f, repeated.time, true);
    assert(repeated.wheel.pending() == 0);
    assert(repeated.wheel.configure(1, wheel_high_resolution)); // Idempotent: do not re-anchor.
    repeated.settle(); assert(repeated.total > 60);

    // Changing gain or host resolution clears both delayed and queued travel.
    Rig change(1, wheel_high_resolution);
    change.sample(.1f, 1000, false); assert(change.wheel.pending() != 0);
    assert(change.wheel.configure(2, wheel_high_resolution));
    assert(change.wheel.pending() == 0);
    change.settle(); assert(change.total == 0);
    change.sample(.2f, 1000, false);
    assert(change.wheel.configure(2, 1));
    change.settle(); assert(change.total == 0);
    for (float bad : {0.f, .099f, 10.01f, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()})
        assert(!change.wheel.configure(bad, 1));
    assert(!change.wheel.configure(1, 2));

    // Invalid, stale, backward-time, and impossible samples discard history.
    for (int failure = 0; failure < 6; ++failure) {
        Rig r(1, wheel_high_resolution);
        r.sample(.1f, 1000, false); assert(r.wheel.pending() != 0);
        if (failure == 0) r.wheel.update(.2f, ++r.time, false);
        if (failure == 1) r.wheel.update(std::numeric_limits<float>::quiet_NaN(), ++r.time, true);
        if (failure == 2) r.wheel.update(.2f, r.time += 21000, true);
        if (failure == 3) r.wheel.update(.2f, --r.time, true);
        if (failure == 4) r.wheel.update(2.f, ++r.time, true);
        if (failure == 5) r.wheel.update(.2f, 0, true);
        assert(r.wheel.pending() == 0);
    }
    // Saturate safely under congestion; a reset cannot replay a backlog.
    for (float direction : {-1.f, 1.f}) {
        Rig r(10, wheel_high_resolution);
        for (int i = 1; i < 1000; ++i) r.sample(direction * i * .1f, 1000, false);
        assert(r.wheel.pending() == direction * r.wheel.maximum_pending);
        r.wheel.reset(); r.settle(); assert(r.total == 0);
    }
    // Mapping is time-based rather than dependent on a particular update rate.
    for (int64_t interval : {500, 1000, 4000, 10000}) {
        Rig r(1, wheel_high_resolution);
        for (int64_t elapsed = interval; elapsed <= 1000000; elapsed += interval)
            r.sample(static_cast<float>(elapsed) * 1e-6f, interval);
        r.settle();
        assert(std::abs(r.total - 120 / r.wheel.step_radians) <= 1);
    }
}
