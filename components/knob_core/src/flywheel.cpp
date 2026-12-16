#include "flywheel.hpp"
#include <algorithm>
#include <cmath>

namespace knob {
float FlywheelEnvelope::capacity(float voltage_limit) {
    if (!std::isfinite(voltage_limit)) return 0;
    // Reserve 10% of the voltage circle plus winding drop for both the
    // 60 mA loss model and 60 mA corrective authority. No field weakening.
    constexpr float ke = CurrentObserver::flux * electrical_per_mechanical;
    return std::clamp((.90f * voltage_limit - CurrentObserver::nominal_resistance * .120f) / ke,
                      0.f, maximum_speed);
}

FlywheelLimits FlywheelEnvelope::step(const FlywheelFeedback& f, float reference, float dt) {
    auto& m = limits_;
    if (!(dt > 0 && dt <= .002f) || !std::isfinite(f.velocity) || !std::isfinite(f.fast_velocity) ||
        !std::isfinite(f.voltage.d) || !std::isfinite(f.voltage.q) || !std::isfinite(f.tracking_error) ||
        !std::isfinite(f.capacity) || f.capacity < 0 || !std::isfinite(reference)) {
        reset();
        m = {0, 0, FlywheelLimit::observer, true, true};
        return m;
    }
    const float available = capacity(f.voltage_limit);
    // A supply dip is effective on the next control tick. Replenish at
    // 100 rad/s per second so a noisy bus cannot repeatedly relaunch a hold.
    m.max_hold_speed = initialized_ ? std::min(available, m.max_hold_speed + 100.f * dt) : available;
    initialized_ = true;
    const float ceiling = m.max_hold_speed;
    const float speed = std::abs(f.velocity);
    const float peak = std::max(speed, std::abs(f.fast_velocity));
    const float voltage2 = f.voltage.d * f.voltage.d + f.voltage.q * f.voltage.q;
    const bool clipped = voltage2 >= .99f * f.voltage_limit * f.voltage_limit;
    // A single noisy current pair is not evidence that the rotor cannot
    // be sustained. Only the signed, persistent tracking error is useful.
    tracking_error_ += dt / (.010f + dt) * (f.tracking_error - tracking_error_);
    const bool saturated = clipped || std::abs(tracking_error_) > .060f;
    const bool no_current = f.current_limited || f.capacity <= 0;
    const bool starving = speed > 10 && (saturated || no_current || !f.observer_valid);
    starved_s_ = starving ? std::min(.020f, starved_s_ + dt) : std::max(0.f, starved_s_ - dt);
    // The instantaneous scale and hard cutoff have no deadband. Debounce
    // only release of an existing reference at the quantized upper edge.
    const bool out_of_range = speed > ceiling + .5f;
    over_s_ = out_of_range ? std::min(resume_s, over_s_ + dt) : 0;
    const bool voltage_bound = ceiling < maximum_speed;
    const auto speed_reason = voltage_bound ? FlywheelLimit::voltage : FlywheelLimit::speed;
    const bool hard_limit = peak >= ceiling + fade_band || ceiling == 0 ||
                            std::abs(reference) > ceiling;
    const bool unavailable = starved_s_ >= .020f - 1e-7f;
    if (hard_limit || over_s_ >= resume_s - 1e-7f || unavailable) {
        m.reason = unavailable ? (!f.observer_valid ? FlywheelLimit::observer :
            no_current ? FlywheelLimit::current : FlywheelLimit::voltage) : speed_reason;
        m.coasting = true;
        quiet_s_ = 0;
    }
    if (m.coasting) {
        m.freeze = true;
        m.scale = 0;
        quiet_s_ = !hard_limit && speed <= ceiling && !starving && f.observer_valid && !no_current ?
            quiet_s_ + dt : 0;
        if (quiet_s_ < resume_s - 1e-7f) return m;
        m.coasting = false;
        quiet_s_ = 0;
    }
    // The 10 ms velocity estimate rejects threshold chatter. A faster
    // independent reading can always force zero at the hard boundary.
    const float x = std::clamp((speed - ceiling) / fade_band, 0.f, 1.f);
    const float desired = 1.f - x * x * (3.f - 2.f * x);
    m.scale = std::min(desired, m.scale + dt / fade_in_s);
    m.freeze = starving || out_of_range || m.scale < desired;
    m.reason = out_of_range ? speed_reason : starving && !f.observer_valid ? FlywheelLimit::observer :
        no_current ? FlywheelLimit::current : (saturated || voltage_bound) ?
        FlywheelLimit::voltage : FlywheelLimit::none;
    return m;
}

float FlywheelEnvelope::apply(float request, float limit) const {
    if (!std::isfinite(request) || !(limit > 0 && limit <= max_motor_current) ||
        !initialized_ || limits_.coasting) return 0;
    return std::clamp(request, -limit, limit) * limits_.scale;
}
} // namespace knob
