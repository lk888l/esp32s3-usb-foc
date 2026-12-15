#pragma once
#include "wheel_hid.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace knob::usb {
// Read-only encoder consumer. No motor configuration or haptic state is used.
// Smooth measured travel, not velocity extrapolation: stopping cannot coast
// indefinitely. Small angular hysteresis rejects encoder noise at every gain.
class WheelTracker {
public:
    static constexpr int steps_per_turn = 36;
    static constexpr float minimum_gain = .1f, maximum_gain = 10.f;
    static constexpr float tau = 6.2831853071795864769f;
    static constexpr float step_radians = tau / steps_per_turn;
    static constexpr float smoothing_us = 8000.f;
    static constexpr float deadband_radians = .0005f;
    static constexpr int64_t maximum_gap_us = 20000;
    static constexpr int maximum_pending = 32767;
    bool configure(float gain, uint16_t multiplier) {
        if (!std::isfinite(gain) || gain < minimum_gain || gain > maximum_gain ||
            (multiplier != 1 && multiplier != wheel_high_resolution)) return false;
        if (gain_ != gain || multiplier_ != multiplier) {
            gain_ = gain; multiplier_ = multiplier; reset();
        }
        return true;
    }
    void reset() {
        anchored_ = false; residual_ = 0; pending_ = 0; timestamp_ = 0;
        filter_error_ = 0; hysteresis_ = 0;
    }
    // False also ends any touch gesture built from the previous measurement stream.
    bool update(float angle, int64_t timestamp, bool valid) {
        if (!valid || !std::isfinite(angle) || timestamp <= 0) { reset(); return false; }
        if (anchored_ && timestamp == timestamp_) return true;
        if (!anchored_ || timestamp < timestamp_ || timestamp - timestamp_ > maximum_gap_us) {
            reset(); anchored_ = true; previous_ = angle; timestamp_ = timestamp; return false;
        }
        const float dt = static_cast<float>(timestamp - timestamp_);
        const float delta = std::remainder(angle - previous_, tau);
        const float max_delta = .02f + 200.0f * dt * 1e-6f;
        previous_ = angle; timestamp_ = timestamp;
        if (std::abs(delta) > max_delta) { reset(); return false; }
        // Error-state form avoids precision loss after many complete turns.
        filter_error_ += delta;
        const float filtered_delta = filter_error_ * dt / (smoothing_us + dt);
        filter_error_ -= filtered_delta;
        hysteresis_ += filtered_delta;
        const float travel = hysteresis_ - std::clamp(hysteresis_, -deadband_radians, deadband_radians);
        hysteresis_ -= travel;
        residual_ += travel / step_radians * gain_ * multiplier_;
        int ticks = 0;
        if (residual_ > .55f) ticks = static_cast<int>(std::ceil(residual_ - .55f));
        else if (residual_ < -.55f) ticks = static_cast<int>(std::floor(residual_ + .55f));
        residual_ -= static_cast<float>(ticks);
        // Bound congestion. A long host stall is separately rebased by the sender.
        pending_ = std::clamp(pending_ + ticks, -maximum_pending, maximum_pending);
        return true;
    }
    int16_t pending() const { return static_cast<int16_t>(pending_); }
    void sent(int16_t ticks) { pending_ -= ticks; }
private:
    bool anchored_ = false;
    float gain_ = 1;
    uint16_t multiplier_ = 1;
    float previous_ = 0, residual_ = 0, filter_error_ = 0, hysteresis_ = 0;
    int pending_ = 0;
    int64_t timestamp_ = 0;
};
}
