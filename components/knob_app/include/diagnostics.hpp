#pragma once
#include "control.hpp"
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
enum class DiagnosticProfile { normal, step, release, travel };
struct DiagnosticPlan {
    Mode mode = Mode::detents;
    float velocity = 50, current = .15f;
    int drive_us = 300000, observe_us = 2000000;
    DiagnosticAxis axis = DiagnosticAxis::q;
    DiagnosticProfile profile = DiagnosticProfile::normal;
    float travel_rad = 0;
};
inline bool valid_diagnostic_plan(const DiagnosticPlan& plan, float current_limit) {
    if (static_cast<int>(plan.mode) < 0 || static_cast<int>(plan.mode) >= mode_count ||
        !std::isfinite(plan.current) || !std::isfinite(plan.velocity) ||
        !std::isfinite(current_limit)) return false;
    if (plan.profile == DiagnosticProfile::release && plan.axis != DiagnosticAxis::q) return false;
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
        std::abs(plan.velocity) >= 1 && std::abs(plan.velocity) <= 60 &&
        plan.drive_us >= 50000 && plan.drive_us <= 3000000 &&
        plan.observe_us >= 500000 && plan.observe_us <= 10000000;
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
    int travel_handoff_us = 0;
    DiagnosticTail tail{};
#endif
};
}
