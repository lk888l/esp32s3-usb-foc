#pragma once
#include "control.hpp"
#include "flywheel.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace knob {
#ifdef CONFIG_KNOB_DIAGNOSTIC_CAPACITY
constexpr int diagnostic_capacity = CONFIG_KNOB_DIAGNOSTIC_CAPACITY;
#else
constexpr int diagnostic_capacity = 2048;
#endif
// Explicit, diagnostics-only plateau. Never renew its deadline while active.
// The caller retains the ordinary current/speed limits and fault handling.
class DiagnosticHold {
public:
    bool start(float current, float velocity, float angle, float width, float limit, int64_t now) {
        if (active() || !std::isfinite(current) || !std::isfinite(velocity) ||
            !std::isfinite(angle) || !std::isfinite(width) || !std::isfinite(limit) ||
            now < 0 || std::abs(current) < .04f || std::abs(current) > .25f ||
            std::abs(current) > limit || std::abs(velocity) >= 2 || width <= 0) return false;
        current_ = current; origin_ = angle; excursion_ = std::min(width * .25f, .05f);
        until_ = now + 750000; return true;
    }
    bool active() const { return until_ != 0; }
    bool must_stop(int64_t now, float angle, float velocity) const {
        return active() && (now >= until_ || !std::isfinite(angle) || !std::isfinite(velocity) ||
               std::abs(angle - origin_) > excursion_ || std::abs(velocity) >= 5);
    }
    float current() const { return current_; }
    void reset() { *this = {}; }
private:
    int64_t until_ = 0;
    float current_ = 0, origin_ = 0, excursion_ = 0;
};
enum class DiagnosticAxis { q, d };
enum class DiagnosticProfile { normal, step, release, travel, flick, touch, compensated, high_speed_flick };
struct DiagnosticPlan {
    Mode mode = Mode::detents;
    float velocity = 50, current = .15f;
    int drive_us = 300000, observe_us = 2000000;
    DiagnosticAxis axis = DiagnosticAxis::q;
    DiagnosticProfile profile = DiagnosticProfile::normal;
    float travel_rad = 0, touch_velocity = 0;
    bool high_speed() const { return profile == DiagnosticProfile::high_speed_flick; }
    bool fingertip() const { return profile == DiagnosticProfile::flick || profile == DiagnosticProfile::touch || high_speed(); }
    bool handoff_trace() const {
        return profile == DiagnosticProfile::step || profile == DiagnosticProfile::release ||
               profile == DiagnosticProfile::travel;
    }
};
constexpr int touch_start_us = 600000;
inline bool valid_diagnostic_plan(const DiagnosticPlan& plan, float current_limit) {
    if (static_cast<int>(plan.mode) < 0 || static_cast<int>(plan.mode) >= mode_count ||
        !std::isfinite(plan.current) || !std::isfinite(plan.velocity) ||
        !std::isfinite(current_limit)) return false;
    if (plan.profile == DiagnosticProfile::release && plan.axis != DiagnosticAxis::q) return false;
    if (plan.high_speed())
        return plan.axis == DiagnosticAxis::q && plan.mode == Mode::frictionless &&
            std::abs(plan.velocity) >= 10 && std::abs(plan.velocity) <= FlywheelEnvelope::maximum_speed &&
            plan.current >= .02f && plan.current <= .12f && plan.current <= current_limit &&
            plan.drive_us >= 250000 && plan.drive_us <= 1200000 &&
            plan.observe_us >= 500000 && plan.observe_us <= 10000000;
    if (plan.profile == DiagnosticProfile::touch &&
        (!std::isfinite(plan.touch_velocity) || std::abs(plan.touch_velocity) > 12 ||
         plan.drive_us < touch_start_us + 50000)) return false;
    if ((plan.fingertip() || plan.profile == DiagnosticProfile::compensated) &&
        (plan.axis != DiagnosticAxis::q || plan.mode != Mode::frictionless ||
         std::abs(plan.velocity) > 12 || plan.current > .12f ||
         plan.current > current_limit || plan.drive_us > 1200000)) return false;
    if (plan.profile == DiagnosticProfile::travel &&
        (plan.axis != DiagnosticAxis::q || !(plan.travel_rad >= .005f && plan.travel_rad <= 1.2f) ||
         plan.current > .12f || std::abs(plan.velocity) > 12 || plan.drive_us > 600000)) return false;
    if (plan.profile == DiagnosticProfile::step && (plan.axis != DiagnosticAxis::d || plan.mode != Mode::free ||
            plan.current > .25f || plan.drive_us < 600000 || plan.drive_us > 2000000)) return false;
    if (plan.axis == DiagnosticAxis::d)
        return plan.velocity == 0 && plan.current >= .05f && plan.current <= 3.0f && plan.current <= current_limit &&
            plan.drive_us >= 50000 && plan.drive_us <= 30000000 &&
            plan.observe_us >= 100000 && plan.observe_us <= 1000000;
    return plan.axis == DiagnosticAxis::q && plan.current >= .02f && plan.current <= .25f &&
          std::abs(plan.velocity) >= (plan.profile == DiagnosticProfile::flick ? .3f : 1.f) &&
          std::abs(plan.velocity) <= 60 &&
        plan.drive_us >= 50000 && plan.drive_us <= 3000000 &&
        plan.observe_us >= 500000 && plan.observe_us <= 10000000;
}
// A moving spring and dashpot emulate a fingertip. Use the same finite
// trajectory for each run. The controller does not get the release time,
// drive velocity or a signal to bypass its normal acquisition.
KNOB_IRAM inline float diagnostic_flick(const DiagnosticPlan& plan, int64_t elapsed_us,
                                       float displacement, float velocity, float haptics) {
    if (elapsed_us < 0 || elapsed_us >= plan.drive_us) return haptics;
    // In touch tests, coast freely between launch and contact. The caller
    // rebases displacement at contact, so the finger starts at the rotor.
    const bool touch = plan.profile == DiagnosticProfile::touch && elapsed_us >= 300000;
    if (touch && elapsed_us < touch_start_us) return haptics;
    const float t = float(touch ? elapsed_us - touch_start_us : elapsed_us) * 1e-6f;
    const float rise = plan.high_speed() ? .250f : .060f;
    const float ramp = std::min(1.f, t / rise);
    if (plan.high_speed()) {
        // The integral of smoothstep is x^3 - x^4/2. Speed and acceleration
        // are continuous at both ends, so the spring need not pay off a
        // position lag during the flywheel's first two steady windows.
        const float speed = plan.velocity * (ramp * ramp * (3.f - 2.f * ramp));
        const float position = plan.velocity * (t < rise ?
            t * ramp * ramp * (1.f - .5f * ramp) : t - .5f * rise);
        const float acceleration = plan.velocity / rise * (6.f * ramp * (1.f - ramp));
        // Inertial feedforward is limited to 36 mA at 100 rad/s, inside
        // the shared finger budget. No trajectory data enters the hold.
        const float effort = 1.5f * (position - displacement) + .018f * (speed - velocity) +
            .000060f * acceleration;
        return std::clamp(haptics + std::clamp(effort, -plan.current, plan.current), -plan.current, plan.current);
    }
    const float speed = touch ? plan.touch_velocity : plan.velocity * ramp;
    const float position = touch ? speed * t : plan.velocity * (t < rise ? .5f * ramp * t : t - .5f * rise);
    const float effort = .85f * (position - displacement) + .015f * (speed - velocity);
    return std::clamp(haptics + std::clamp(effort, -plan.current, plan.current), -plan.current, plan.current);
}
// Independent of trace decimation and the USB supervisor's polling period.
KNOB_IRAM inline const char* diagnostic_speed_guard(const DiagnosticPlan& plan, float velocity,
                                                    float fast, float available) {
    if (!plan.high_speed())
        return std::abs(velocity) > 75 ? "diagnostic_speed_guard" : nullptr;
    const float requested = std::abs(plan.velocity);
    if (!(std::abs(velocity) <= requested + 10 && std::abs(fast) <= requested + 10))
        return "diagnostic_speed_guard";
    if (!(available >= requested)) return "diagnostic_voltage_margin";
    return nullptr;
}
// A low-current nudge ends at the requested mechanical displacement. The
// original time limit remains an upper bound, even if the rotor never moves.
KNOB_IRAM inline bool diagnostic_travel_reached(const DiagnosticPlan& plan, float delta) {
    return plan.profile == DiagnosticProfile::travel &&
        (plan.velocity < 0 ? -delta : delta) >= plan.travel_rad;
}
enum class DiagnosticDAction { drive, release, complete, motion_fault };
// These deadlines and motion bounds have no dependency on ADC validity. The
// motor task evaluates them before accepting or rejecting a current frame.
KNOB_IRAM inline DiagnosticDAction diagnostic_d_action(const DiagnosticPlan& plan,
        int64_t elapsed_us, float displacement, float velocity) {
    if (!std::isfinite(displacement) || !std::isfinite(velocity) ||
        std::abs(displacement) > .15f || std::abs(velocity) > 5.0f)
        return DiagnosticDAction::motion_fault;
    if (elapsed_us < 0 || elapsed_us >= int64_t(plan.drive_us) + plan.observe_us)
        return DiagnosticDAction::complete;
    return elapsed_us >= plan.drive_us ? DiagnosticDAction::release : DiagnosticDAction::drive;
}
KNOB_IRAM inline float diagnostic_d_target(const DiagnosticPlan& plan, int64_t elapsed_us) {
    if (elapsed_us < 0 || elapsed_us >= plan.drive_us) return 0;
    // Preserve the 200 ms ramp and a steady plateau. The final 80 ms
    // alternates 25% and 100% demand every 13 control periods so all three
    // ADC pairs see both edges. Keep the normal limiter and release deadline.
    if (plan.profile == DiagnosticProfile::step && elapsed_us >= plan.drive_us - 80000) {
        const auto offset = static_cast<uint32_t>(elapsed_us - (plan.drive_us - 80000));
        return plan.current * ((offset / 2600U) % 2 ? 1.0f : .25f);
    }
    const float t = std::min(1.0f, elapsed_us / 200000.0f);
    return plan.current * t * t * (3.0f - 2.0f * t);
}
KNOB_IRAM inline float limit_diagnostic_d_current(CurrentLimiter& limiter, float requested,
        Dq measured, float phase_peak, float limit, float dt) {
    // The normal limiter reserves its d input for the orthogonal axis. During
    // positive d injection, actual Iq occupies that reserve; Id is regulated.
    return limiter.step(requested, {measured.q, measured.d}, phase_peak, limit, dt);
}
template<int capacity = diagnostic_capacity>
constexpr int diagnostic_capture_period_us(const DiagnosticPlan& plan) {
    static_assert(capacity > 1);
    const int total = plan.drive_us + plan.observe_us;
    const int minimum = std::max(200, (total + capacity - 2) / (capacity - 1));
    if (!pwm_sampling_window_constrained || minimum == 200) return minimum;
    // At 5 kHz, every third burst starts on the same measured phase.
    // Sampling e.g. every 15 frames aliases one pair's offset into a DC
    // error. Round up to a non-multiple of three and leave 50 us between
    // the capture threshold and the intended task wakeup for timing jitter.
    int frames = (minimum + 50 + 199) / 200;
    if (frames % 3 == 0) ++frames;
    return frames * 200 - 50;
}
struct DiagnosticSample {
    uint32_t elapsed_us = 0;
    float angle = 0, velocity = 0, target = 0, iq = 0, id = 0;
    float scale = 0, voltage_q = 0, phase_peak = 0;
    uint32_t flags = 0; // stage: low byte, 8: paused, 9: speed limited, 10: quiet, 11: hold, 16/18: phase indices
    float velocity_fast = 0, voltage_d = 0;
    uint16_t adc_raw_a = 0, adc_raw_b = 0;
    int16_t sample_start_tick = 0, sample_end_tick = 0;
    float target_d = 0;
    float hold_phase = 0, hold_reference = 0, hold_correction = 0, hold_feedforward = 0;
#if CONFIG_KNOB_CURRENT_TRACE
    struct CurrentTrace {
        uint32_t sample_us = 0, latch = 0;
        uint16_t skew_us = 0, compare[3][3]{};
        float electrical = 0, bus = 0;
        float id = 0, iq = 0, resistance = 0;
        uint32_t observer_cycles = 0;
        uint8_t observer_result = 0, used = 0;
    } trace{};
#endif
};
// A full-rate trace fills in ~102 ms. Keep monitoring every fresh encoder
// reading after 100 ms so a delayed limit cycle cannot pass as a clean stop.
struct DiagnosticTail {
    uint32_t count = 0;
    float low = 0, high = 0, peak_fast = 0, sum_squared = 0;
    KNOB_IRAM void observe(int64_t age_us, float angle, float fast) {
        if (age_us < 100000) return;
        if (!count) low = high = angle;
        ++count;
        low = std::min(low, angle);
        high = std::max(high, angle);
        peak_fast = std::max(peak_fast, std::abs(fast));
        sum_squared += fast * fast;
    }
};
struct DiagnosticSummary {
    bool busy = false, cancelled = false, recovered = false;
    DiagnosticAxis axis = DiagnosticAxis::q;
    int stage = 0; // 0 idle, 1 preparing, 2 drive, 3 release, 4 complete, 5 aborted, 6 capture, 7 frozen
    int count = 0;
    uint32_t muted_samples = 0;
    float peak_speed = 0, peak_current = 0;
#if CONFIG_KNOB_CURRENT_TRACE
    // Check every release frame, including the gaps between saved samples.
    uint32_t tracking_samples = 0, saturated_samples = 0, limited_samples = 0;
    bool lost_hold = false;
    float release_reference = 0, speed_sum = 0, squared_error = 0;
    // A short dip can disappear before the next USB poll or saved trace
    // row. Retain the actual supply reading used by the speed guard.
    int min_bus_us = -1;
    float min_bus_voltage = 0, min_hold_speed = 0;
    KNOB_IRAM void observe_bus(int64_t elapsed_us, float bus, float capacity) {
        if (min_bus_us < 0 || bus < min_bus_voltage) {
            min_bus_us = static_cast<int>(elapsed_us);
            min_bus_voltage = bus;
            min_hold_speed = capacity;
        }
    }
    KNOB_IRAM void observe_hold(int phase, float reference, float speed) {
        if (phase != 2 || reference == 0) {
            if (tracking_samples || phase != 4) lost_hold = true;
            return;
        }
        if (!tracking_samples) release_reference = reference;
        if (reference != release_reference) lost_hold = true;
        const float error = speed - release_reference;
        ++tracking_samples;
        speed_sum += error;
        squared_error += error * error;
    }
    int travel_handoff_us = 0;
    DiagnosticTail tail{};
#endif
};
}
