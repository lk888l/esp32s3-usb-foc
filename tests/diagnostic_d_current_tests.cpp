#include "diagnostics.hpp"
#include <cassert>
#include <cmath>
#include <limits>
using namespace knob;

int main() {
    for (float sign : {-1.f, 1.f}) {
        DiagnosticPlan fast{Mode::frictionless, sign * 100, .10f, 600000, 10000000,
                            DiagnosticAxis::q, DiagnosticProfile::high_speed_flick};
        assert(valid_diagnostic_plan(fast, .1f) && fast.fingertip());
        assert(!valid_diagnostic_plan(fast, .09f));
        assert(!diagnostic_speed_guard(fast, 100 * sign, 110 * sign, 100));
        assert(diagnostic_speed_guard(fast, 100 * sign, 110.1f * sign, 100));
        assert(diagnostic_speed_guard(fast, 111 * sign, 90 * sign, 100));
        assert(diagnostic_speed_guard(fast, 0, 0, 99.99f));
        assert(diagnostic_flick(fast, 0, 0, 0, 0) == 0);
        assert(std::abs(diagnostic_flick(fast, 125000, 2.34375f * sign, 50 * sign, 0) -
                        .036f * sign) < 1e-5f);
        assert(diagnostic_flick(fast, 125000, 0, 0, .05f * sign) == .10f * sign);
        assert(std::abs(diagnostic_flick(fast, 250000, 12.5f * sign, 100 * sign, 0)) < 1e-5f);
        assert(diagnostic_flick(fast, 600000, 0, 0, .013f) == .013f);
        fast.current = .1201f; assert(!valid_diagnostic_plan(fast, .8f));
        fast.current = .12f; fast.drive_us = 249999; assert(!valid_diagnostic_plan(fast, .8f));
        fast.drive_us = 1200001; assert(!valid_diagnostic_plan(fast, .8f));
        fast.drive_us = 600000; fast.velocity = sign * 100.01f; assert(!valid_diagnostic_plan(fast, .8f));
        fast.velocity = sign * 10; fast.mode = Mode::detents; assert(!valid_diagnostic_plan(fast, .8f));
        fast.mode = Mode::frictionless; fast.axis = DiagnosticAxis::d; assert(!valid_diagnostic_plan(fast, .8f));
        fast.axis = DiagnosticAxis::q; fast.profile = DiagnosticProfile::normal;
        fast.velocity = sign * 60.01f;
        assert(!valid_diagnostic_plan(fast, .8f));
        assert(diagnostic_speed_guard(fast, 75.1f * sign, 70, 100));
    }
    DiagnosticPlan flick{Mode::frictionless, 5, .10f, 300000, 1000000, DiagnosticAxis::q, DiagnosticProfile::flick};
    assert(valid_diagnostic_plan(flick, .8f));
    assert(!valid_diagnostic_plan(flick, .08f));
    assert(diagnostic_flick(flick, 100000, 0, 0, .05f) == .10f);
    assert(diagnostic_flick(flick, 100000, 2, 10, -.05f) == -.10f);
    assert(diagnostic_flick(flick, 300000, 2, 10, .03f) == .03f);
    auto touch = flick;
    auto compensated = flick;
    compensated.profile = DiagnosticProfile::compensated;
    assert(!compensated.fingertip() && valid_diagnostic_plan(compensated, .8f));
    assert(!flick.handoff_trace() && !compensated.handoff_trace());
    assert(!valid_diagnostic_plan(compensated, .08f));
    compensated.mode = Mode::free;
    assert(!valid_diagnostic_plan(compensated, .8f));
    compensated.mode = Mode::frictionless;
    compensated.current = .125f;
    assert(!valid_diagnostic_plan(compensated, .8f));
    touch.profile = DiagnosticProfile::touch;
    assert(!touch.handoff_trace());
    assert(!valid_diagnostic_plan(touch, .8f));
    touch.drive_us = 950000;
    assert(valid_diagnostic_plan(touch, .8f));
    assert(diagnostic_flick(touch, 500000, 2, 10, .03f) == .03f);
    assert(diagnostic_flick(touch, touch_start_us, 0, 10, 0) == -.10f);
    touch.touch_velocity = 7;
    assert(diagnostic_flick(touch, touch_start_us, 0, 5, 0) > 0);
    assert(diagnostic_flick(touch, touch.drive_us, 0, 0, .02f) == .02f);
    touch.touch_velocity = -13; assert(!valid_diagnostic_plan(touch, .8f));
    auto slow = flick;
    slow.velocity = -.3f; assert(valid_diagnostic_plan(slow, .8f));
    slow.profile = DiagnosticProfile::normal; assert(!valid_diagnostic_plan(slow, .8f));
    slow.profile = DiagnosticProfile::flick;
    slow.velocity = .299f; assert(!valid_diagnostic_plan(slow, .8f));
    flick.velocity = 13; assert(!valid_diagnostic_plan(flick, .8f));
    flick.velocity = 2; flick.drive_us = 1200001; assert(!valid_diagnostic_plan(flick, .8f));
    flick.drive_us = 1200000; flick.mode = Mode::free; assert(!valid_diagnostic_plan(flick, .8f));
    DiagnosticPlan identification{Mode::free, 0, .16f, 800000, 100000, DiagnosticAxis::d, DiagnosticProfile::step};
    auto release = identification;
    release.profile = DiagnosticProfile::release;
    assert(release.handoff_trace());
    assert(!valid_diagnostic_plan(release, .8f));
    release.axis = DiagnosticAxis::q;
    release.velocity = -26;
    release.observe_us = 500000;
    assert(valid_diagnostic_plan(release, .8f));
    release.current = .251f;
    assert(!valid_diagnostic_plan(release, .8f));
    DiagnosticTail tail;
    tail.observe(99999, 100, -55);
    assert(tail.count == 0);
    tail.observe(100000, -10, 1);
    tail.observe(100400, -10.5f, -2);
    tail.observe(101000, -10.1f, 0);
    assert(tail.count == 3 && tail.peak_fast == 2 && tail.sum_squared == 5 && tail.high - tail.low == .5f);
    DiagnosticPlan nudge{Mode::reference_on_off, -6, .08f, 400000, 600000,
                          DiagnosticAxis::q, DiagnosticProfile::travel, .58f};
    assert(valid_diagnostic_plan(nudge, .8f));
    assert(!diagnostic_travel_reached(nudge, .60f));
    assert(!diagnostic_travel_reached(nudge, -.579f));
    assert(diagnostic_travel_reached(nudge, -.58f));
    nudge.velocity = 6;
    assert(diagnostic_travel_reached(nudge, .581f));
    assert(!diagnostic_travel_reached(release, -1));
    for (float bad : {0.f, 1.201f, std::numeric_limits<float>::quiet_NaN()}) {
        auto copy = nudge;
        copy.travel_rad = bad;
        assert(!valid_diagnostic_plan(copy, .8f));
    }
    nudge.drive_us = 600001;
    assert(!valid_diagnostic_plan(nudge, .8f));
    nudge.drive_us = 400000;
    nudge.current = .121f;
    assert(!valid_diagnostic_plan(nudge, .8f));
    nudge.current = .08f;
    nudge.velocity = 13;
    assert(!valid_diagnostic_plan(nudge, .8f));
    nudge.axis = DiagnosticAxis::d;
    nudge.velocity = 0;
    assert(!valid_diagnostic_plan(nudge, .8f));
    assert(valid_diagnostic_plan(identification, .25f));
    assert(!valid_diagnostic_plan(identification, .15f));
    assert(diagnostic_d_target(identification, 0) == 0);
    assert(std::abs(diagnostic_d_target(identification, 100000) - .08f) < 1e-6f);
    assert(diagnostic_d_target(identification, 719999) == .16f);
    assert(diagnostic_d_target(identification, 720000) == .04f);
    assert(diagnostic_d_target(identification, 722599) == .04f);
    assert(diagnostic_d_target(identification, 722600) == .16f);
    assert(diagnostic_d_target(identification, 800000) == 0);
    for (int elapsed = 0; elapsed < identification.drive_us; elapsed += 200) {
        float d = diagnostic_d_target(identification, elapsed);
        assert(d >= 0 && d <= identification.current);
    }
    identification.current = .251f;
    assert(!valid_diagnostic_plan(identification, .8f));
    identification.current = .16f;
    identification.drive_us = 599999;
    assert(!valid_diagnostic_plan(identification, .8f));
    identification.drive_us = 2000001;
    assert(!valid_diagnostic_plan(identification, .8f));
    identification.drive_us = 2000000;
    identification.mode = Mode::spring;
    assert(!valid_diagnostic_plan(identification, .8f));
    identification.mode = Mode::free;
    identification.axis = DiagnosticAxis::q;
    identification.velocity = 10;
    identification.observe_us = 500000;
    assert(!valid_diagnostic_plan(identification, .8f));
    DiagnosticPlan plan{Mode::free, 0, 3, 30000000, 1000000, DiagnosticAxis::d};
    assert(valid_diagnostic_plan(plan, 3));
    assert(!valid_diagnostic_plan(plan, 2.99f));
    plan.velocity = 10;
    assert(!valid_diagnostic_plan(plan, 3));
    plan.velocity = 0;
    plan.current = 3.001f;
    assert(!valid_diagnostic_plan(plan, 4.5f));
    plan.current = -.1f;
    assert(!valid_diagnostic_plan(plan, 3));
    plan.current = .049f;
    assert(!valid_diagnostic_plan(plan, 3));
    plan.current = .05f;
    assert(valid_diagnostic_plan(plan, 3));
    plan.drive_us = 30000001;
    assert(!valid_diagnostic_plan(plan, 3));
    plan.drive_us = 49999;
    assert(!valid_diagnostic_plan(plan, 3));
    plan.drive_us = 50000; plan.observe_us = 100000;
    assert(valid_diagnostic_plan(plan, 3));
    plan.observe_us = 99999;
    assert(!valid_diagnostic_plan(plan, 3));
    plan.observe_us = 1000001;
    assert(!valid_diagnostic_plan(plan, 3));
    plan = {Mode::free, 0, 3, 300000, 500000, DiagnosticAxis::d};

    // A short run cannot bypass the fixed 200 ms smooth ramp. The requested
    // current is not a claim that the plateau was reached before cutoff.
    assert(diagnostic_d_target(plan, -1) == 0);
    assert(diagnostic_d_target(plan, 0) == 0);
    assert(std::abs(diagnostic_d_target(plan, 100000) - 1.5f) < 1e-6f);
    assert(diagnostic_d_target(plan, 200000) == 3);
    assert(diagnostic_d_target(plan, 299999) == 3);
    assert(diagnostic_d_target(plan, 300000) == 0);
    auto short_plan = plan; short_plan.drive_us = 50000;
    assert(diagnostic_d_target(short_plan, 49999) < .47f);
    assert(diagnostic_d_target(short_plan, 50000) == 0);

    using Action = DiagnosticDAction;
    assert(diagnostic_d_action(plan, 299999, 0, 0) == Action::drive);
    assert(diagnostic_d_action(plan, 300000, 0, 0) == Action::release);
    assert(diagnostic_d_action(plan, 799999, 0, 0) == Action::release);
    assert(diagnostic_d_action(plan, 800000, 0, 0) == Action::complete);
    // No ADC/control step is needed between these observations: an arbitrarily
    // missing burst still reaches the fixed stop, rather than extending a run.
    assert(diagnostic_d_action(plan, 900000, 0, 0) == Action::complete);
    assert(diagnostic_d_action(plan, 100, .15f, 5) == Action::drive);
    assert(diagnostic_d_action(plan, 100, .1501f, 0) == Action::motion_fault);
    assert(diagnostic_d_action(plan, 100, -.1501f, 0) == Action::motion_fault);
    assert(diagnostic_d_action(plan, 100, 0, 5.01f) == Action::motion_fault);
    assert(diagnostic_d_action(plan, 100, 0, -5.01f) == Action::motion_fault);
    assert(diagnostic_d_action(plan, 100, 0, std::numeric_limits<float>::quiet_NaN()) == Action::motion_fault);

    CurrentLimiter limiter;
    limiter.reset(3);
    // Intended Id consumes the regulated axis, not the orthogonal reserve.
    assert(std::abs(limit_diagnostic_d_current(limiter, 3, {2.5f, 0}, 2.5f, 3, .0002f) - 3) < 1e-6f);
    limiter.reset(3);
    assert(std::abs(limit_diagnostic_d_current(limiter, 3, {0, 2}, 2, 3, .0002f) - std::sqrt(5.0f)) < 1e-6f);
    // Genuine measured excess retains the same foldback as ordinary Iq control.
    limiter.reset(3);
    assert(limit_diagnostic_d_current(limiter, 3, {3.5f, 0}, 3.5f, 3, .0002f) < 3);
    assert(limit_diagnostic_d_current(limiter, 0, {2, 0}, 2, 3, .0002f) == 0);

    // The complete longest run, including release, fits the fixed trace buffer.
    plan.drive_us = 30000000; plan.observe_us = 1000000;
    const int period = diagnostic_capture_period_us(plan);
    assert(period >= 200);
    assert((plan.drive_us + plan.observe_us - 1) / period + 1 <= diagnostic_capacity);
    DiagnosticPlan legacy;
    assert(valid_diagnostic_plan(legacy, .08f)); // Existing q stimulus is still limited by the live current budget.
    assert(legacy.axis == DiagnosticAxis::q);
    DiagnosticPlan hold{Mode::frictionless, 1, .1f, 3000000, 10000000};
    assert(valid_diagnostic_plan(hold, .1f));
    const int hold_period = diagnostic_capture_period_us(hold);
    assert((hold.drive_us + hold.observe_us - 1) / hold_period + 1 <= diagnostic_capacity);
    // A 512-row trace used to log just one ADC pair for all three plans
    // (15, 18 and 24 control periods per sample respectively).
    for (const int duration : {1450000, 1750000, 2370000, 31000000}) {
        DiagnosticPlan trace{};
        trace.drive_us = duration - 250000;
        trace.observe_us = 250000;
        const int threshold = diagnostic_capture_period_us<512>(trace);
        const int frames = (threshold + 199) / 200;
        assert(frames % 3 != 0 && frames * 200 - threshold >= 50);
        assert((duration - 1) / threshold + 1 <= 512);
    }
    hold.drive_us++; assert(!valid_diagnostic_plan(hold, .1f)); hold.drive_us--;
    hold.observe_us++; assert(!valid_diagnostic_plan(hold, .1f)); hold.observe_us--;
    hold.velocity = .999f; assert(!valid_diagnostic_plan(hold, .1f));
    hold.velocity = -1; assert(valid_diagnostic_plan(hold, .1f));
    hold.mode = static_cast<Mode>(mode_count); assert(!valid_diagnostic_plan(hold, .1f));
}
