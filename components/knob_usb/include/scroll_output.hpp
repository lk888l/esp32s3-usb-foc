#pragma once
#include "touchpad_gesture.hpp"
#include "touchpad_hid.hpp"
#include "wheel_tracker.hpp"

namespace knob::usb {
// The worker and HID feature callbacks serialize access to this state on CPU0.
class ScrollOutput {
public:
    bool touchpad_mode() const { return features_.reporting().mode == touchpad::Mode::touchpad; }
    bool surface_enabled() const { return features_.reporting().switches & touchpad::surface_switch; }
    uint16_t mouse_multiplier() const { return resolution_.multiplier(); }
    float gain() const { return gain_; }
    uint32_t reports() const { return reports_; }
    uint32_t steps() const { return steps_; }

    bool set_gain(float gain) {
        if (!tracker_.configure(gain, motion_multiplier())) return false;
        if (gain != gain_) gesture_.cancel();
        gain_ = gain;
        return true;
    }
    uint16_t get_feature(uint8_t id, std::span<uint8_t> payload) const {
        return features_.get_feature(id, payload);
    }
    void set_feature(uint8_t id, std::span<const uint8_t> payload) {
        const bool pad = touchpad_mode(), surface = surface_enabled();
        if (!features_.set_feature(id, payload)) return;
        if (pad != touchpad_mode() || surface != surface_enabled()) cancel();
        tracker_.configure(gain_, motion_multiplier());
    }
    void cancel() { tracker_.reset(); gesture_.cancel(); }
    void reset_host() {
        features_.reset();
        tracker_.configure(gain_, motion_multiplier());
        tracker_.reset();
        gesture_.forget_host_contacts();
        last_touch_ = {};
        blocked_since_ = -1;
    }

    // allow_motion excludes a final owed UP: even a disabled/faulted device must
    // release at the last delivered position. Never replay motion from an outage.
    template<class Submit>
    bool poll(float angle, int64_t sample_us, int64_t now, bool allow_motion, bool writable, Submit submit) {
        const bool ready = allow_motion && surface_enabled() && std::isfinite(angle) &&
            sample_us > 0 && sample_us <= now && now - sample_us <= WheelTracker::maximum_gap_us;
        if (blocked_since_ >= 0 && now - blocked_since_ > WheelTracker::maximum_gap_us) cancel();
        if (!tracker_.update(angle, sample_us, ready)) gesture_.cancel();
        const int16_t ticks = tracker_.pending();
        if (touchpad_mode() && ticks) {
            gesture_.add_delta(ticks, now);
            tracker_.sent(ticks);
        }
        bool accepted = writable;
        if (writable && surface_enabled()) {
            // An UP owed to the previous collection precedes any mouse report. No
            // new DOWN can be proposed after cancel() until fresh motion qualifies.
            if (auto frame = gesture_.next_frame(now)) {
                constexpr touchpad::Reporting pad{touchpad::Mode::touchpad, touchpad::surface_switch};
                const auto report = touchpad::input_report(pad, last_touch_,
                    touchpad::two_finger_contacts(frame->down, frame->y), now);
                accepted = report && submit(touchpad::id::touch, *report);
                if (accepted) {
                    last_touch_ = *report;
                    steps_ += std::abs(gesture_.acknowledge(*frame, now));
                    ++reports_;
                }
            } else if (!touchpad_mode() && ticks) {
                accepted = submit(touchpad::id::mouse, wheel_report(ticks));
                if (accepted) { tracker_.sent(ticks); steps_ += std::abs(int{ticks}); ++reports_; }
            }
        }
        if (accepted) blocked_since_ = -1;
        else if (blocked_since_ < 0) blocked_since_ = now;
        return ready;
    }
private:
    uint16_t motion_multiplier() const { return touchpad_mode() ? wheel_high_resolution : mouse_multiplier(); }
    WheelResolution resolution_;
    touchpad::Features features_{resolution_};
    WheelTracker tracker_;
    TouchpadGesture gesture_;
    touchpad::InputReport last_touch_{};
    float gain_ = 1;
    uint32_t reports_ = 0, steps_ = 0;
    int64_t blocked_since_ = -1;
};
}
