#include "calibration_sequence.hpp"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>

using namespace knob;

namespace {
bool error_is(const CalibrationSequence& sequence, const char* text) {
    return sequence.report().error && std::strcmp(sequence.report().error, text) == 0;
}

struct Simulation {
    CalibrationSequence sequence;
    CalibrationPlan plan{};
    int64_t now = 1000;
    unsigned samples = 0;
    int direction = 1, mechanical_turns = 0;
    float pole_pairs = 7, electrical_zero = 6.25f;
    int verify_corruption_point = -1; // Negative selects every held-out point, as before.
    float verify_corruption_error = .25f;
    float tracking_ratio = 1, tracking_q = 0;
    float phase_resistance = 8;
    std::array<float, 3> probe_offset{};
    float phase_a_gain = 1;
    bool invert_reverse = false;
    bool saturated = false, missing_phase = false, missing_primary = false, swapped_phases = false;
    bool verify_corruption = false, mechanical_jitter = false;
    bool retry_hysteresis = false;
    bool local_scan_error = false;
    unsigned jitter_attempts = 0;
    float commanded_peak_current = 0;

    explicit Simulation(CalibrationPlan requested = {}) : plan(requested) {
        assert(sequence.start(plan, now));
    }

    CalibrationSequenceInput input() {
        const auto command = sequence.command();
        const auto& report = sequence.report();
        CalibrationSequenceInput value;
        value.now_us = now;
        value.available_voltage_limit = plan.voltage_limit;
        value.rotor_angle = direction * (command.angle + electrical_zero) / pole_pairs + mechanical_turns * tau;
        if ((mechanical_jitter || report.attempts <= jitter_attempts) && report.stage == CalibrationStage::align)
            value.rotor_angle += (samples % 2 ? .006f : -.006f);
        if (retry_hysteresis && report.attempts == 1) {
            if (report.stage == CalibrationStage::forward) value.rotor_angle += direction * .10f / pole_pairs;
            if (report.stage == CalibrationStage::reverse) value.rotor_angle -= direction * .10f / pole_pairs;
        }
        if (local_scan_error && report.point_index == 12 &&
            (report.stage == CalibrationStage::forward || report.stage == CalibrationStage::reverse))
            value.rotor_angle += direction * .28f / pole_pairs;
        if (verify_corruption && report.stage == CalibrationStage::verify &&
            (verify_corruption_point < 0 || report.point_index == static_cast<unsigned>(verify_corruption_point)))
            value.rotor_angle += direction * verify_corruption_error / pole_pairs;
        const float d = command.voltage_mode ? command.voltage_d / phase_resistance : command.current * tracking_ratio;
        const float q = command.voltage_mode ? 0 : tracking_q;
        const float alpha = d * std::cos(command.angle) - q * std::sin(command.angle);
        const float beta = d * std::sin(command.angle) + q * std::cos(command.angle);
        value.currents = {alpha, -.5f * alpha + .8660254038f * beta, -.5f * alpha - .8660254038f * beta};
        if (report.stage == CalibrationStage::phase_check) {
            value.currents[0] *= phase_a_gain;
            for (unsigned p = 0; p < 3; ++p) {
                if (invert_reverse && (report.point_index & 1U)) value.currents[p] *= -1;
                value.currents[p] += probe_offset[p];
            }
        }
        if (swapped_phases) std::swap(value.currents[0], value.currents[1]);
        value.measured_phases = missing_primary ? std::array<int, 2>{1, 2} :
            missing_phase ? std::array<int, 2>{0, 1} :
            std::array<int, 2>{static_cast<int>(samples % 3), static_cast<int>((samples + 1) % 3)};
        value.output_voltage = command.voltage_mode ? command.voltage_d :
            saturated ? plan.voltage_limit : 8.0f * d;
        return value;
    }

    void step(int interval_us = 1000) {
        now += interval_us;
        ++samples;
        const auto before = sequence.command();
        commanded_peak_current = std::max(commanded_peak_current, before.current);
        assert(before.current <= plan.max_current + .000001f);
        assert(before.voltage_d <= std::min(.5f, plan.voltage_limit) + .000001f);
        sequence.tick(input());
        if (!sequence.report().passed) assert(!sequence.candidate().valid);
    }

    void run() {
        while (sequence.running() && samples < 150000) step();
        assert(!sequence.running());
        assert(sequence.command().done);
        assert(sequence.command().current == 0 && sequence.command().voltage_d == 0);
    }

    void until(CalibrationStage target) {
        while (sequence.running() && sequence.report().stage != target && samples < 150000) step();
        assert(sequence.report().stage == target);
    }
};

void test_rewired_heldout_points() {
    // Representative zeros before/after the ADC fix. Only the selected
    // held-out point is perturbed; neither scan contains the injected error.
    struct HeldoutCase { int point; float error; };
    constexpr HeldoutCase cases[] = {{-1, 0}, {2, .20351648f}, {3, .21641397f}, {5, -.27354050f}};
    constexpr float tolerance = .0002f;
    static_assert(CalibrationSequence::maximum_verification_error == .20f);
    for (int direction : {-1, 1}) for (float zero : {1.8401218f, 1.8459103f}) {
        for (int turns : {-5, 0, 9}) for (const auto& test : cases) {
            // Leave current headroom so an erroneous verify retry is observable.
            Simulation sim({.24f, .25f, 3.0f});
            sim.direction = direction;
            sim.electrical_zero = zero;
            sim.mechanical_turns = turns;
            sim.verify_corruption = test.point >= 0;
            sim.verify_corruption_point = test.point;
            sim.verify_corruption_error = test.error;
            sim.until(CalibrationStage::verify);
            const auto fitted = sim.sequence.report().fit_result;
            assert(!fitted.error && !sim.sequence.candidate().valid);
            assert(fitted.calibration.direction == direction && fitted.calibration.pole_pairs == 7);
            assert(std::abs(wrap_signed(fitted.calibration.electrical_zero - zero)) < tolerance);
            assert(fitted.residual_rms < tolerance && fitted.residual_max < tolerance);
            assert(sim.sequence.report().verify_points == 0 && sim.sequence.report().attempts == 1);

            sim.run();
            const auto& report = sim.sequence.report();
            const auto& after = report.fit_result;
            assert(report.phase_check_passed && report.forward_points == 29 && report.reverse_points == 29);
            assert(report.attempts == 1 && report.current == sim.plan.current);
            assert(sim.commanded_peak_current <= sim.plan.current + .000001f);
            assert(sim.sequence.command().voltage_mode && sim.sequence.command().reset_controller);
            assert(sim.sequence.command().done && sim.sequence.command().current == 0 &&
                   sim.sequence.command().voltage_d == 0);
            // Verification may change acceptance, but must not refit any scan evidence.
            assert(after.error == fitted.error);
            assert(after.calibration.direction == fitted.calibration.direction);
            assert(after.calibration.pole_pairs == fitted.calibration.pole_pairs);
            assert(after.calibration.electrical_zero == fitted.calibration.electrical_zero);
            assert(after.forward_zero == fitted.forward_zero && after.reverse_zero == fitted.reverse_zero);
            assert(after.forward_pole_pairs == fitted.forward_pole_pairs &&
                   after.reverse_pole_pairs == fitted.reverse_pole_pairs && after.pole_pairs == fitted.pole_pairs);
            assert(after.residual_rms == fitted.residual_rms && after.residual_max == fitted.residual_max);
            assert(after.direction_difference == fitted.direction_difference &&
                   after.hysteresis_max == fitted.hysteresis_max);
            assert(after.coverage == fitted.coverage && after.concentration == fitted.concentration);
            if (test.point < 0) {
                assert(report.passed && report.stage == CalibrationStage::complete && !report.error);
                assert(report.verify_points == 6 && report.verification_max < tolerance);
                assert(report.verification_samples == 6);
                for (float error : report.verification_errors) assert(std::abs(error) < tolerance);
                const auto candidate = sim.sequence.candidate();
                assert(candidate.valid && candidate.direction == direction && candidate.pole_pairs == 7);
                assert(candidate.electrical_zero == fitted.calibration.electrical_zero);
            } else {
                assert(!report.passed && report.stage == CalibrationStage::failed);
                assert(error_is(sim.sequence, "calibration_verification"));
                assert(report.point_index == static_cast<unsigned>(test.point));
                assert(report.verify_points == static_cast<unsigned>(test.point));
                assert(report.verification_samples == report.verify_points + 1);
                assert(std::abs(report.verification_errors[test.point] - test.error) < tolerance);
                assert(report.verification_max > .20f);
                assert(std::abs(report.verification_max - std::abs(test.error)) < tolerance);
                assert(!sim.sequence.candidate().valid && !after.calibration.valid);
                assert(sim.sequence.command().error == report.error);
                sim.step();
                const auto& stopped = sim.sequence.check_timeout(sim.now + CalibrationSequence::maximum_duration_us);
                assert(error_is(sim.sequence, "calibration_verification"));
                assert(sim.sequence.report().stage == CalibrationStage::failed);
                assert(sim.sequence.report().attempts == 1 && !sim.sequence.candidate().valid);
                assert(stopped.done && stopped.voltage_mode && stopped.reset_controller);
                assert(stopped.current == 0 && stopped.voltage_d == 0);
            }
        }
    }
}

static void test_verification_approach() {
    Simulation sim;
    sim.until(CalibrationStage::verify);
    for (unsigned i = 0; i < 6; ++i) {
        const float target = (5 * i + .5f) * pi / 2;
        const auto started = sim.now;
        int64_t last_motion = started;
        bool went_past = false, came_back = false;
        while (sim.sequence.running() && sim.sequence.report().point_index == i) {
            assert(sim.sequence.report().point_target == target);
            const float previous = sim.sequence.command().angle;
            sim.step();
            const float angle = sim.sequence.command().angle;
            // The same speed ceiling applies to the short reversal segments.
            assert(std::abs(angle - previous) <= 1.5f * tau * .001f + .00001f);
            if (angle > target + .2f) went_past = true;
            if (went_past && angle < target - .1f) came_back = true;
            if (angle != target) last_motion = sim.now;
        }
        const auto& report = sim.sequence.report();
        assert(went_past && came_back && report.verify_points == i + 1);
        assert(sim.now - last_motion >= CalibrationSequence::settling_us + CalibrationSequence::averaging_us);
        assert(sim.now - started <= CalibrationSequence::maximum_point_us);
        assert(report.observed_command == target);
        assert(std::abs(report.observed_angle * 7 - target - sim.electrical_zero) < .0001f);
    }
    assert(sim.sequence.report().passed);
    // Discard motion history on a forced zero. Neither side of the pause
    // may contribute to a mixed qualification window.
    Simulation recovering;
    recovering.until(CalibrationStage::verify);
    for (unsigned i = 0; i < 245; ++i) recovering.step();
    const auto paused_at = recovering.now;
    recovering.sequence.invalidate(paused_at + 500, true);
    assert(recovering.sequence.command().current == 0);
    recovering.step();
    assert(recovering.sequence.command().current == 0);
    while (recovering.sequence.running() && recovering.now - paused_at < 500000) {
        recovering.step();
        assert(recovering.sequence.report().verify_points == 0);
    }
    recovering.run();
    assert(recovering.sequence.report().passed);
}

static void test_verification_window_restarts() {
    // On the rewired board two rejected ADC groups late in the fourth
    // approach left less than 150 ms before the point deadline. A rejected
    // group must discard the partial window, never extend the deadline.
    static_assert(CalibrationSequence::maximum_point_us == 2000000);
    static_assert(CalibrationSequence::averaging_us == 150000);
    static_assert(CalibrationSequence::settling_us == 150000);
    constexpr int tick_us = 200; // 5 kHz on the S3
    Simulation sim;
    sim.direction = -1;
    sim.until(CalibrationStage::verify);
    while (sim.sequence.running() && sim.sequence.report().point_index < 3) sim.step();
    const auto started = sim.now;
    const auto target = sim.sequence.report().point_target;
    int64_t moving = started;
    while (sim.sequence.running() && sim.now - moving < 10000) {
        const float previous = sim.sequence.command().angle;
        sim.step(tick_us);
        assert(std::abs(sim.sequence.command().angle - previous) <= 1.5f * tau * tick_us * 1e-6f + .00001f);
        if (sim.sequence.command().angle != target) moving = sim.now;
    }
    assert(sim.sequence.running() && sim.sequence.report().verify_points == 3);
    Simulation interrupted = sim;
    int64_t reject_at = moving + CalibrationSequence::settling_us + CalibrationSequence::averaging_us - 2000;
    int64_t last_rejection = 0;
    for (int i = 0; i < 3; ++i) {
        while (sim.sequence.running() && sim.now < reject_at) sim.step(tick_us);
        assert(sim.sequence.running() && sim.sequence.report().verify_points == 3);
        last_rejection = sim.now + tick_us;
        sim.sequence.invalidate(last_rejection);
        assert(!sim.sequence.feedback_paused());
        sim.step(2 * tick_us);
        reject_at += CalibrationSequence::averaging_us - 2000;
    }
    while (sim.sequence.running() && sim.sequence.report().verify_points == 3) sim.step(tick_us);
    assert(sim.sequence.report().verify_points == 4);
    assert(sim.now - last_rejection >= CalibrationSequence::averaging_us);
    assert(sim.now - started <= CalibrationSequence::maximum_point_us);
    sim.run();
    assert(sim.sequence.report().passed);

    // If no contiguous window can be obtained, still stop at two seconds.
    while (interrupted.sequence.running()) {
        if ((interrupted.now - started) % 100000 == 0) {
            interrupted.sequence.invalidate(interrupted.now + tick_us);
            interrupted.step(2 * tick_us);
        } else interrupted.step(tick_us);
    }
    assert(error_is(interrupted.sequence, "calibration_point_timeout"));
    assert(interrupted.now - started <= CalibrationSequence::maximum_point_us + 1000);
    assert(interrupted.sequence.report().verification_samples == 3);
    assert(interrupted.sequence.command().current == 0 && !interrupted.sequence.candidate().valid);
}

void test_phase_windows() {
    // A transition resets PI by design. A single rejected sample immediately
    // after it must not cause a feedback pause or restart the voltage probe.
    {
        Simulation sim;
        while (sim.sequence.running() && sim.sequence.report().point_index == 0) sim.step(200);
        assert(sim.sequence.report().point_index == 1 && sim.sequence.command().reset_controller);
        assert(!sim.sequence.feedback_paused());
        sim.sequence.invalidate(sim.now + 200);
        assert(!sim.sequence.feedback_paused());
        sim.step(400);
        assert(!sim.sequence.command().reset_controller && !sim.sequence.feedback_paused());
        // An unobserved phase reaches its own deadline first.
        sim.sequence.invalidate(sim.now + CalibrationSequence::feedback_zero_after_us);
        assert(error_is(sim.sequence, "calibration_phase_feedback_stale"));
        assert(sim.sequence.command().voltage_d == 0);
    }
    // Reproduce a common 23 mA shift on B-. Every subwindow must still
    // have the right raw polarity and excitation. A persistent mismatch
    // cannot pass by being split into several windows.
    for (bool persistent : {false, true}) {
        Simulation sim;
        for (unsigned step = 0; step < 6; ++step) {
            const auto started = sim.now;
            assert(sim.sequence.report().point_index == step);
            while (sim.sequence.running() && sim.sequence.report().stage == CalibrationStage::phase_check &&
                   sim.sequence.report().point_index == step && sim.now - started < 2100000) {
                assert(std::abs(sim.sequence.command().angle - step * pi / 3) < 1e-5f);
                sim.probe_offset.fill(step == 5 && (persistent || sim.now - started < 550000) ? .023f : 0);
                sim.step(200);
            }
            assert(sim.now - started >= 950000 && sim.now - started < 1000000);
        }
        if (persistent) {
            assert(error_is(sim.sequence, "calibration_phase_ratio"));
            assert(!sim.sequence.report().phase_check_passed && !sim.sequence.candidate().valid);
        } else {
            assert(sim.sequence.report().phase_check_passed);
            assert(std::abs(sim.sequence.report().reverse_phase_currents[1][1] + .0625f - .023f / 3) < .0001f);
        }
    }
    {
        Simulation sim;
        while (sim.now < 725000) sim.step(200);
        // A polarity error in the last window would be masked in the mean.
        sim.probe_offset[1] = .04f;
        sim.run();
        assert(error_is(sim.sequence, "calibration_phase_polarity"));
        assert(sim.sequence.report().point_index == 0);
    }
    {
        Simulation sim;
        sim.probe_offset[0] = .012f;
        while (sim.now < 600000) sim.step(200);
        assert(sim.sequence.report().phase_currents[0][0] > .07f);
        sim.sequence.invalidate(sim.now + 100, true);
        assert(sim.sequence.feedback_paused());
        sim.probe_offset = {};
        const auto paused_at = sim.now;
        while (sim.sequence.running() && sim.sequence.report().point_index == 0) sim.step(200);
        assert(sim.now - paused_at >= 950000 && sim.sequence.report().point_index == 1);
        assert(!sim.sequence.feedback_paused());
        assert(std::abs(sim.sequence.report().phase_currents[0][0] - .0625f) < .0001f);
    }
}
}

int main() {
    test_phase_windows();
    // The actual ADC samples always correspond to the PREVIOUS command.
    // Both encoder directions and a zero near 2*pi must produce a valid
    // seven-pole fit and six independent held-out alignments.
    for (int direction : {-1, 1}) {
        Simulation sim;
        sim.direction = direction;
        sim.run();
        const auto& report = sim.sequence.report();
        if (!report.passed) std::cerr << "ideal failure: " << (report.error ? report.error : "none") << '\n';
        assert(report.passed && report.stage == CalibrationStage::complete);
        assert(report.phase_check_passed && report.attempts == 1);
        assert(report.forward_points == 29 && report.reverse_points == 29 && report.verify_points == 6);
        assert(report.verification_max < .002f);
        const auto candidate = sim.sequence.candidate();
        assert(candidate.valid && candidate.direction == direction && candidate.pole_pairs == 7);
        assert(std::abs(wrap_signed(candidate.electrical_zero - sim.electrical_zero)) < .002f);
        for (unsigned vector = 0; vector < 3; ++vector) {
            for (unsigned phase = 0; phase < 3; ++phase) assert(report.phase_samples[vector][phase] >= 3 * 256);
            assert(report.phase_currents[vector][vector] > .05f);
            assert(report.phase_currents[vector][vector] <= sim.plan.max_current);
            assert(report.reverse_phase_currents[vector][vector] < -.05f);
            assert(report.reverse_phase_currents[vector][vector] >= -sim.plan.max_current);
        }
    }

    // A static channel offset can violate a single-ended ratio even with
    // a perfectly balanced winding. Both raw polarities must still be valid.
    {
        Simulation sim;
        sim.probe_offset = {-.012f, -.008f, .004f};
        sim.run();
        const auto& report = sim.sequence.report();
        assert(report.passed && report.phase_check_passed);
        const auto& pos = report.phase_currents[1];
        const auto& neg = report.reverse_phase_currents[1];
        assert(std::abs(pos[0] + .5f * pos[1]) > .25f * pos[1]);
        assert(std::abs(.5f * (pos[0] - neg[0]) + .03125f) < .0001f);
        assert(std::abs(.5f * (pos[0] + neg[0]) - sim.probe_offset[0]) < .0001f);
    }
    {
        Simulation sim;
        sim.probe_offset[0] = .021f;
        sim.run();
        assert(error_is(sim.sequence, "calibration_phase_asymmetry"));
        assert(!sim.sequence.report().phase_check_passed);
    }
    {
        Simulation sim;
        sim.phase_a_gain = .40f;
        sim.run();
        assert(error_is(sim.sequence, "calibration_phase_ratio"));
        assert(!sim.sequence.report().phase_check_passed);
    }
    {
        Simulation sim;
        sim.invert_reverse = true;
        sim.run();
        assert(error_is(sim.sequence, "calibration_phase_excitation"));
        assert(sim.sequence.report().point_index == 1 && !sim.sequence.report().phase_check_passed);
    }
    {
        Simulation sim;
        while (sim.sequence.running() && sim.sequence.report().point_index < 3) sim.step();
        assert(sim.sequence.report().stage == CalibrationStage::phase_check);
        sim.missing_primary = true;
        sim.run();
        assert(error_is(sim.sequence, "calibration_phase_feedback_stale"));
        assert(!sim.sequence.report().phase_check_passed);
    }

    // The old single-cycle tolerance admitted six and eight pole pairs.
    // Full-scan fitting rejects both, without increasing excitation.
    for (float poles : {6.0f, 8.0f}) {
        Simulation sim;
        sim.pole_pairs = poles;
        sim.run();
        assert(!sim.sequence.report().passed && sim.sequence.report().attempts == 1);
        assert(sim.sequence.report().error);
        assert(sim.sequence.report().fit_result.pole_pairs > poles - .01f &&
               sim.sequence.report().fit_result.pole_pairs < poles + .01f);
        assert(!sim.sequence.candidate().valid);
    }

    // Reconstructed third-phase values never substitute for physically
    // observing that phase, even when the synthetic current sum is perfect.
    {
        Simulation sim;
        sim.missing_phase = true;
        sim.run();
        assert(error_is(sim.sequence, "calibration_phase_feedback_stale"));
        assert(!sim.sequence.report().phase_check_passed);
    }
    // A missing primary phase must keep the probe de-energized. Its two
    // half-sized currents otherwise allow the unseen primary to exceed the
    // requested current cap while the phase-coverage check waits.
    {
        Simulation sim({.04f, .04f, 2});
        sim.missing_primary = true;
        while (sim.sequence.running()) {
            assert(sim.sequence.command().voltage_d == 0);
            sim.step();
        }
        assert(error_is(sim.sequence, "calibration_phase_feedback_stale"));
        assert(sim.sequence.command().voltage_mode && sim.sequence.command().voltage_d == 0);
        assert(sim.now < 10000);
    }
    // Losing the highest-current channel after the ramp has started must
    // stop within its own freshness budget, even if other ADC data continues.
    {
        Simulation sim({.04f, .04f, 2});
        while (sim.now < 100000) sim.step();
        assert(sim.sequence.running() && sim.sequence.command().voltage_d > 0);
        sim.missing_primary = true;
        const auto lost_at = sim.now;
        while (sim.sequence.running()) sim.step();
        assert(error_is(sim.sequence, "calibration_phase_feedback_stale"));
        assert(sim.now - lost_at <= 3000);
        assert(sim.sequence.command().voltage_mode && sim.sequence.command().voltage_d == 0);
    }
    {
        Simulation sim;
        while (sim.now < 100000) sim.step();
        sim.sequence.check_timeout(sim.now + 2001);
        assert(error_is(sim.sequence, "calibration_phase_feedback_stale"));
        assert(sim.sequence.command().voltage_mode && sim.sequence.command().voltage_d == 0);
    }
    {
        Simulation sim;
        sim.swapped_phases = true;
        sim.run();
        assert(error_is(sim.sequence, "calibration_phase_excitation"));
        assert(sim.sequence.report().attempts == 1);
    }
    {
        Simulation sim({.08f, .16f, .05f});
        sim.run();
        assert(error_is(sim.sequence, "calibration_phase_excitation"));
    }
    // A small requested budget cannot be bypassed by the voltage-mode phase
    // probe. Lower resistance must lower its probe voltage or cause a stop.
    {
        Simulation sim({.02f, .02f, 2});
        sim.phase_resistance = 1;
        sim.run();
        assert(!sim.sequence.report().passed && sim.sequence.report().attempts == 1);
        assert(error_is(sim.sequence, "calibration_phase_excitation") ||
               error_is(sim.sequence, "calibration_phase_current_high"));
    }
    {
        Simulation sim({.08f, .08f, 2});
        sim.phase_resistance = .25f;
        sim.run();
        if (sim.sequence.report().phase_check_passed) {
            for (unsigned p = 0; p < 3; ++p)
                assert(sim.sequence.report().phase_currents[p][p] <= sim.plan.max_current);
        } else assert(error_is(sim.sequence, "calibration_phase_current_high"));
    }

    // Sustained under-current cannot pass through the previous 35% gap.
    // A saturated driver and a failed current loop are reported distinctly.
    for (bool saturated : {false, true}) {
        Simulation sim;
        sim.tracking_ratio = .70f;
        sim.saturated = saturated;
        sim.run();
        assert(error_is(sim.sequence, saturated ? "calibration_voltage_saturated" : "calibration_current_tracking"));
        assert(sim.sequence.report().attempts == 1);
    }
    {
        Simulation sim;
        sim.tracking_q = .025f;
        sim.run();
        assert(error_is(sim.sequence, "calibration_current_tracking"));
    }
    {
        Simulation sim;
        sim.until(CalibrationStage::align);
        const auto aligned_at = sim.now;
        while (sim.sequence.running() && sim.now - aligned_at < 750000) {
            sim.tracking_ratio = sim.now - aligned_at < 700000 ? .70f : 1.0f;
            sim.step();
        }
        sim.tracking_ratio = 1;
        sim.run();
        assert(sim.sequence.report().passed && sim.sequence.report().attempts == 1);
    }
    {
        Simulation sim;
        sim.tracking_ratio = .70f;
        sim.mechanical_jitter = true;
        sim.run();
        assert(error_is(sim.sequence, "calibration_current_tracking"));
        assert(sim.sequence.report().attempts == 1);
    }

    // Mechanical instability can trigger a bounded current increase; an
    // always-moving rotor reaches the attempt cap without infinite retries.
    {
        Simulation sim({.08f, .16f, 2.0f});
        sim.jitter_attempts = 1;
        sim.run();
        assert(sim.sequence.report().passed && sim.sequence.report().attempts == 2);
        assert(std::abs(sim.sequence.report().current - .12f) < .000001f);
    }
    {
        Simulation sim({.08f, .16f, 2.0f});
        sim.mechanical_jitter = true;
        sim.run();
        assert(error_is(sim.sequence, "calibration_alignment_unstable"));
        assert(std::abs(sim.sequence.report().mechanical_range - .012f) < 1e-5f);
        assert(sim.sequence.report().mechanical_range > CalibrationSequence::maximum_mechanical_range);
        assert(sim.sequence.report().attempts == 3 && sim.sequence.report().current == .16f);
    }
    {
        Simulation sim;
        sim.retry_hysteresis = true;
        sim.run();
        assert(sim.sequence.report().passed && sim.sequence.report().attempts == 2);
        assert(sim.sequence.report().forward_points == 29 && sim.sequence.report().reverse_points == 29);
    }

    // A local 0.28-rad scan error passes the global fit. Use one available
    // full step before verification, never in response to a held-out error.
    for (const auto plan : {CalibrationPlan{}, CalibrationPlan{.16f, .16f, 3.0f},
                            CalibrationPlan{.24f, .25f, 3.0f}}) {
        Simulation sim(plan);
        sim.local_scan_error = true;
        sim.until(CalibrationStage::verify);
        const auto& r = sim.sequence.report();
        const bool stepped = plan.current == .16f && plan.max_current == .25f;
        assert(r.attempts == (stepped ? 2U : 1U) && !sim.sequence.candidate().valid);
        assert(std::abs(r.current - (stepped ? .24f : plan.current)) < .00001f);
        assert(r.fit_result.residual_max > .2f && r.fit_result.residual_max < .35f);
        assert(!r.verification_samples && !r.verify_points);
        sim.run();
        assert(r.passed && r.verification_samples == 6 && r.verification_max < .02f);
    }
    {
        Simulation sim;
        sim.local_scan_error = true;
        sim.saturated = true;
        sim.run();
        assert(sim.sequence.report().attempts == 1 && sim.commanded_peak_current <= .16f);
    }

    // New held-out data must be able to reject an apparently perfect fit.
    {
        Simulation sim;
        sim.verify_corruption = true;
        sim.run();
        assert(error_is(sim.sequence, "calibration_verification"));
        assert(sim.sequence.report().fit_result.residual_rms < .002f);
        assert(sim.sequence.report().verification_max > .24f);
        assert(sim.sequence.report().verify_points == 0 && !sim.sequence.candidate().valid);
    }

    test_rewired_heldout_points();
    test_verification_approach();
    test_verification_window_restarts();

    // A single rejected frame clears the qualification window without
    // restarting the trajectory/current ramp or granting more point time.
    {
        Simulation sim;
        sim.until(CalibrationStage::forward);
        for (unsigned n = 0; n < 200; ++n) sim.step();
        const auto before = sim.sequence.command();
        sim.sequence.invalidate(sim.now + 500);
        assert(sim.sequence.command().current == before.current);
        assert(sim.sequence.command().angle == before.angle);
        sim.run();
        assert(sim.sequence.report().passed);
    }
    // Explicit feedback recovery removes drive and requires a fresh ramp;
    // the old average cannot satisfy a point immediately after recovery.
    {
        Simulation sim;
        sim.until(CalibrationStage::forward);
        for (unsigned n = 0; n < 200; ++n) sim.step();
        sim.sequence.invalidate(sim.now + 500, true);
        assert(sim.sequence.command().current == 0 && sim.sequence.command().reset_controller);
        assert(sim.sequence.command().voltage_mode && sim.sequence.command().voltage_d == 0);
        const unsigned points = sim.sequence.report().forward_points;
        sim.step();
        assert(sim.sequence.command().current == 0);
        for (unsigned n = 0; n < 100; ++n) sim.step();
        assert(sim.sequence.report().forward_points == points);
        sim.run();
        assert(sim.sequence.report().passed);
    }
    {
        Simulation sim;
        sim.until(CalibrationStage::align);
        const auto& command = sim.sequence.invalidate(sim.now + CalibrationSequence::feedback_zero_after_us);
        assert(command.current == 0 && command.reset_controller && sim.sequence.feedback_paused());
        sim.sequence.check_timeout(sim.now + 10001);
        assert(error_is(sim.sequence, "calibration_feedback_stale"));
        assert(sim.sequence.command().done && sim.sequence.command().current == 0);
    }
    // Repeated invalidation can never fabricate a stable window from wall
    // time. Fresh frames keep the feedback alive, while the point expires.
    {
        Simulation sim;
        sim.until(CalibrationStage::forward);
        while (sim.sequence.running()) {
            sim.sequence.invalidate(sim.now + 500);
            sim.step();
        }
        assert(error_is(sim.sequence, "calibration_point_timeout"));
        assert(sim.sequence.report().forward_points == 0);
    }

    // The overall deadline and cancellation operate without further ADC
    // input, preserve terminal state, and never expose a candidate.
    {
        Simulation sim;
        sim.sequence.check_timeout(sim.now + CalibrationSequence::maximum_duration_us);
        assert(error_is(sim.sequence, "calibration_timeout"));
        assert(sim.sequence.command().done && !sim.sequence.candidate().valid);
    }
    {
        Simulation sim;
        sim.until(CalibrationStage::forward);
        sim.sequence.abort();
        assert(sim.sequence.report().cancelled && !sim.sequence.report().passed);
        assert(sim.sequence.command().done && sim.sequence.command().current == 0);
        assert(!sim.sequence.candidate().valid);
        sim.step();
        assert(sim.sequence.report().stage == CalibrationStage::cancelled);
    }

    // Malformed plans and sample identity/values fail before acceptance.
    {
        CalibrationSequence sequence;
        assert(!sequence.start({.08f, .04f, 2}, 0));
        assert(error_is(sequence, "calibration_current_range"));
        assert(!sequence.start({.08f, .16f, 3.1f}, 0));
        assert(error_is(sequence, "calibration_voltage_range"));
        assert(!sequence.start({std::numeric_limits<float>::quiet_NaN(), .16f, 2}, 0));
        assert(error_is(sequence, "calibration_plan_nonfinite"));
    }
    {
        Simulation sim;
        auto input = sim.input();
        input.now_us += 1000;
        input.measured_phases = {1, 1};
        sim.sequence.tick(input);
        assert(error_is(sim.sequence, "calibration_phase_sample_invalid"));
    }
    {
        Simulation sim;
        auto input = sim.input();
        input.now_us += 1000;
        input.currents[2] = std::numeric_limits<float>::quiet_NaN();
        sim.sequence.tick(input);
        assert(error_is(sim.sequence, "calibration_sample_invalid"));
    }
    {
        Simulation sim;
        sim.step();
        sim.sequence.tick(sim.input());
        assert(error_is(sim.sequence, "calibration_sample_order"));
    }
    std::cout << "PASS: bounded measured-phase checks, bidirectional calibration, independent verification, adaptive current, feedback gaps and terminal safety.\n";
}
