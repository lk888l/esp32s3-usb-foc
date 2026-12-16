#include "cogging.hpp"
#include "diagnostics.hpp"
#include "frictionless.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>

using namespace knob;
namespace {
constexpr float dt = .0002f;
constexpr int track = frictionless_detail::FRICTIONLESS_HOLD_TRACK;
constexpr CarrierCompare zero{2000, 2000, 2000};

void limits_test() {
    DiagnosticSummary diag;
    assert(diag.min_bus_us == -1);
    diag.observe_bus(0, 11.55f, 63);
    diag.observe_bus(123400, 11.08f, 59.7f);
    diag.observe_bus(123600, 11.55f, 63);
    assert(diag.min_bus_us == 123400 && diag.min_bus_voltage == 11.08f && diag.min_hold_speed == 59.7f);
    assert(FlywheelEnvelope::capacity(0) == 0);
    assert(FlywheelEnvelope::capacity(std::numeric_limits<float>::infinity()) == 0);
    assert(FlywheelEnvelope::capacity(max_output_voltage(18)) == 100);
    for (float sign : {-1.f, 1.f}) {
        FlywheelEnvelope envelope;
        FlywheelFeedback f{40 * sign, 40 * sign, max_output_voltage(11.55f), {}, 0, .8f, false, true};
        auto s = envelope.step(f, f.velocity, dt);
        const float w = s.max_hold_speed;
        assert(w > 63 && w < 63.3f && !s.coasting && s.scale == 1);
        assert(envelope.apply(sign * .6f, .12f) == sign * .12f);
        f.velocity = f.fast_velocity = sign * (w + 5);
        for (int i = 0; i < 149; ++i) {
            s = envelope.step(f, 0, dt);
            assert(!s.coasting && s.freeze && std::abs(s.scale - .5f) < 1e-5f);
        }
        s = envelope.step(f, 0, dt);
        assert(s.coasting && envelope.apply(1, .8f) == 0);
        f.velocity = f.fast_velocity = 40 * sign;
        for (int i = 0; i < 149; ++i) assert(envelope.step(f, 0, dt).coasting);
        for (int i = 1; i <= 251; ++i) {
            s = envelope.step(f, 0, dt);
            assert(!s.coasting && std::abs(s.scale - std::min(i / 250.f, 1.f)) < 1e-5f);
        }
        f.fast_velocity = sign * (w + 10);
        assert(envelope.step(f, 0, dt).coasting);
        f.fast_velocity = f.velocity;
        f.voltage_limit = max_output_voltage(18);
        assert(envelope.step(f, 0, dt).max_hold_speed < w + .03f);
        for (int i = 0; i < 2500; ++i) s = envelope.step(f, 0, dt);
        assert(s.max_hold_speed == 100 && !s.coasting);
        f.voltage_limit = max_output_voltage(11.55f);
        assert(envelope.step(f, 90 * sign, dt).coasting);
        for (int i = 0; i < 500; ++i) s = envelope.step(f, 0, dt);
        assert(!s.coasting);
        f.voltage = {0, f.voltage_limit};
        for (int i = 0; i < 100; ++i) s = envelope.step(f, 0, dt);
        assert(s.coasting && s.reason == FlywheelLimit::voltage);
        f.voltage = {};
        f.observer_valid = false;
        for (int i = 0; i < 110; ++i) s = envelope.step(f, 0, dt);
        assert(s.coasting && s.reason == FlywheelLimit::observer);
        f.observer_valid = true; f.capacity = 0;
        for (int i = 0; i < 200; ++i) s = envelope.step(f, 0, dt);
        assert(s.coasting && s.reason == FlywheelLimit::current);
        assert(envelope.step(f, 0, .02f).coasting && envelope.apply(1, 1) == 0);
    }
}

struct Rig {
    Frictionless wheel;
    FlywheelEnvelope envelope;
    FlywheelLimits limits;
    AngleTracker encoder;
    HapticSpeedLimiter ordinary;
    HapticTransition transition;
    CoggingCompensator ripple;
    CoggingConfig map{true, true};
    CoggingTable table;
    FrictionlessConfig cfg;
    float bus = 18, budget = .8f, request = 0;
    bool limited = false, valid = true, flywheel = true;
    float error = 0;
    Dq voltage{};
    double origin = .31, angle = origin;
    unsigned tick = 0;

    float run(float speed, const DiagnosticPlan* plan = nullptr, bool hand = true, bool accepted = true) {
        if (!(tick % 2)) {
            const double count = tau / 16384.;
            const float digital = wrap(float(std::round(std::remainder(angle, double(tau)) / count) * count));
            assert(encoder.update(digital, 2 * dt));
            if (flywheel)
                wheel.observe_angle(digital, 0xffff0000u + tick * 200u, map.enabled ? table.lookup(digital) : 0);
        }
        const float slow = encoder.velocity(), fast = encoder.haptic_velocity();
        if (!accepted) {
            wheel.missed_feedback();
            ++tick;
            return request;
        }
        if (!flywheel) {
            // A spring already pinned to its current limit when selected.
            request = ordinary.step(transition.step(.8f, .8f, dt), slow, .8f, dt);
            ++tick;
            return request;
        }
        limits = envelope.step({slow, fast, max_output_voltage(bus), voltage, error, budget, limited, valid},
                               wheel.reference(), dt);
        float raw = wheel.step(cfg, fast, dt, budget, false, ripple.weight(), ripple.residual(), &limits);
        if (limits.coasting || cfg.scale == 0) ripple.reset();
        else raw += ripple.step(map, table, Mode::frictionless, encoder.wrapped_angle(), slow,
                                dt, budget - std::abs(raw), wheel.armed(), wheel.opposing_only());
        if (plan) raw = diagnostic_flick(*plan, tick * 200, angle - origin, fast, raw);
        raw = transition.step(raw, .8f, dt, wheel.armed());
        ordinary.step(raw, slow, .8f, dt);
        request = envelope.apply(raw, .8f);
        if (hand) angle += dt * speed;
        ++tick;
        return request;
    }
};

void gestures_test() {
    for (float sign : {-1.f, 1.f}) {
        for (float duration : {.060f, .15f, .25f, .5f}) {
            Rig r;
            r.map.enabled = false;
            for (int i = 0; i < 4500; ++i) {
                r.run(sign * 80 * std::min(1.f, i * dt / duration));
                if (r.wheel.reference() != 0) assert(sign * r.wheel.reference() > 78);
            }
            assert(std::abs(sign * r.wheel.reference() - 80) < .4f);
            assert(!r.limits.coasting && r.ordinary.paused() && r.ordinary.scale() == 0);
            assert(r.ordinary.step(.8f, 80, .8f, dt) == 0);
            for (float goal : {85.f, 72.f}) {
                for (int i = 0; i < 150; ++i) r.run(sign * goal);
                assert(r.wheel.feedback_weight() <= .5f);
                for (int i = 0; i < 3000; ++i) r.run(sign * goal);
                assert(std::abs(sign * r.wheel.reference() - goal) < .4f);
            }
            // Begin a 20 ms live gain handover immediately before the
            // stop. Even this path must lose the old torque within 10 ms.
            assert(std::abs(r.request) > .001f);
            r.transition.begin();
            for (int i = 0; i < 1000; ++i) {
                r.run(0);
                if (i >= 49) assert(r.wheel.reference() == 0 && r.request == 0);
            }
            for (int i = 0; i < 2000; ++i) r.run(-sign * 60);
            assert(std::abs(sign * r.wheel.reference() + 60) < .4f);
            r.wheel.missed_feedback();
            for (int i = 0; i < 100; ++i) r.run(-sign * 60);
            assert(std::abs(sign * r.wheel.reference() + 60) < .4f);
            r.transition.begin();
            for (int i = 0; i < 2200; ++i) {
                r.run(sign * 55);
                if (!r.wheel.armed()) assert(r.request == 0);
                if (i > 50) assert(r.wheel.reference() * sign >= 0);
            }
            assert(std::abs(sign * r.wheel.reference() - 55) < .4f);
            for (int i = 0; i < 500; ++i) r.run(sign * 115);
            assert(r.limits.coasting && r.request == 0 && r.wheel.reference() == 0);
            for (int i = 0; i < 1800; ++i) r.run(sign * 95);
            assert(std::abs(sign * r.wheel.reference() - 95) < .4f);
            r.bus = 11.55f;
            assert(r.run(sign * 95) == 0 && r.wheel.reference() == 0);
            for (int i = 0; i < 1800; ++i) r.run(sign * 53);
            assert(std::abs(sign * r.wheel.reference() - 53) < .4f);
            r.bus = 18;
            for (int i = 0; i < 2500; ++i) r.run(sign * 53);
            assert(std::abs(sign * r.wheel.reference() - 53) < .4f);
        }
    }
}

// Independent, continuously rotating RL winding and rotor. ADC observations
// come from different carriers. No commanded current enters the plant.
struct Plant {
    static constexpr int direction = -1;
    double alpha = 0, beta = 0, speed = 0;
    double resistance = 9.1, inductance = .00125, acceleration_per_amp = 23000;
    bool held = false;
    static double spatial(double a) {
        // Largest seven harmonics of the 512-bin 22008 calibration,
        // expressed in A at the shaft. The plant is continuous, the map
        // seen by the controller is quantized and current-limited.
        return .016055 * std::cos(14*a-.311071) + .012730 * std::cos(12*a-.498033)
             + .012462 * std::cos(36*a-1.013807) + .009744 * std::cos(28*a+.540001)
             + .002678 * std::cos(7*a+.690293) + .002607 * std::cos(48*a+.417049)
             + .002025 * std::cos(24*a+1.905852);
    }
    void advance(CarrierCompare pwm, double& angle, float bus) {
        constexpr double interval = .00005;
        const double decay = std::exp(-interval * resistance / inductance);
        const double omega = direction * 7 * speed;
        const double a = direction * 7 * angle + .5 * interval * omega;
        const double va = (int(pwm.b) + pwm.c - 2 * pwm.a) * bus / 6000.;
        const double vb = (int(pwm.c) - pwm.b) * bus / (2000 * std::sqrt(3.));
        const double emf = omega * .00638;
        const double s = std::sin(a), c = std::cos(a);
        const double old = direction * (beta * c - alpha * s);
        alpha = alpha * decay + (va + emf * s) * (1 - decay) / resistance;
        beta = beta * decay + (vb - emf * c) * (1 - decay) / resistance;
        const double iq = .5 * (old + direction * (beta * c - alpha * s));
        const double loss = .013 * std::tanh(speed / .12) + .00015 * speed + spatial(angle);
        angle += speed * interval;
        if (!held) speed += interval * acceleration_per_amp * (iq - loss);
    }
    float read(int p) const {
        return float(p == 0 ? alpha : -.5 * alpha + (p == 1 ? .8660254 : -.8660254) * beta);
    }
};

struct MotorRig {
    Rig r;
    Plant motor;
    CurrentObserver obs;
    CurrentFeedback feedback;
    WindingFeedforward winding;
    CurrentLoop pi_loop;
    CurrentLimiter current;
    CarrierCompare pair = zero, tail = zero, pending = zero;
    DiagnosticPlan finger;
    std::mt19937 gen{4381};
    std::normal_distribution<float> noise{0, .004f};
    double peak = 0;
    unsigned pauses = 0, bad = 0;

    MotorRig(float goal, float bus, unsigned drive_ms = 600)
        : finger{Mode::frictionless, goal, .10f, int(drive_ms * 1000), 10000000, DiagnosticAxis::q,
                 std::abs(goal) < 10 ? DiagnosticProfile::flick : DiagnosticProfile::high_speed_flick} {
        assert(valid_diagnostic_plan(finger, .8f));
        current.reset(.8f);
        r.bus = bus;
        for (unsigned i = 0; i < cogging_points; ++i)
            r.table.values[i] = std::lround(motor.spatial(i * tau / cogging_points) / cogging_unit);
    }

    void select(bool flywheel) {
        r.flywheel = flywheel;
        r.wheel.reset();
        r.envelope.reset();
        r.ripple.reset();
        r.transition.reset();
        r.transition.begin();
        winding.reset_targets();
        feedback.reset();
    }

    void step(bool accepted = true) {
        constexpr int sign = Plant::direction;
        const unsigned i = r.tick;
        const float bus = r.bus;
        motor.advance(pair, r.angle, bus);
        motor.advance(tail, r.angle, bus);
        motor.advance(tail, r.angle, bus);
        CurrentFrame frame{};
        frame.midpoint_us = 25 + 200 * i;
        frame.latch = 4 * i;
        frame.skew_us = 50;
        frame.bus = bus;
        frame.before = frame.pair = pair = tail;
        frame.tail = tail = pending;
        const int a = i % 3, b = (i+1) % 3;
        frame.phase[0] = a; frame.phase[1] = b;
        std::array<float, 3> amps{};
        frame.amps[0] = amps[a] = motor.read(a) + noise(gen);
        // The encoder is sampled every other pair at the first TEZ.
        const double position = r.angle;
        motor.advance(pair, r.angle, bus);
        const double after_pair = r.angle;
        frame.amps[1] = amps[b] = motor.read(b) + noise(gen);
        amps[3-a-b] = -amps[a] - amps[b];
        r.angle = position;
        const float requested = r.run(0, &finger, false, accepted);
        r.angle = after_pair;
        if (!accepted) return;
        const float horizon = i % 2 ? .000225f : .000025f;
        const float theta = sign * 7 * (r.encoder.wrapped_angle() + r.encoder.haptic_velocity() * horizon);
        frame.omega_e = sign * 7 * r.encoder.haptic_velocity();
        frame.rotor = park_frame(theta);
        const auto y = obs.step(frame, r.flywheel);
        r.valid = y.valid();
        if (i && !r.valid) ++bad;
        const Dq measured = park(amps, frame.rotor);
        const float phase_peak = std::max({std::abs(amps[0]), std::abs(amps[1]), std::abs(amps[2])});
        const Dq target{0, current.step(sign * requested, measured, phase_peak, .8f, dt)};
        r.budget = current.capacity();
        r.limited = current.limited();
        r.error = target.q - measured.q;
        const auto fb = feedback.step(y, 3, target, measured, r.budget, frame.omega_e);
        assert(!fb.zero && std::abs(target.q) <= .120001f);
        auto ff = winding.step(target, fb.gain, y.result == ObserverResult::tracked);
        const float emf = winding.back_emf(frame.omega_e, dt, r.flywheel) *
            (r.flywheel ? 1.f : r.ordinary.scale());
        pi_loop.track_emf(emf, max_output_voltage(bus), r.flywheel);
        ff.q += emf;
        if (y.result == ObserverResult::tracked) pi_loop.unwind_emf(winding.emf_release());
        if (y.valid()) {
            ff.q += fb.gain * (measured.q - y.dq.q);
            ff.d += fb.gain * (measured.d - y.dq.d);
        }
        r.voltage = pi_loop.step({-measured.d, r.error}, dt, fb.gain, 60, max_output_voltage(bus), ff);
        const auto duty = svpwm(r.voltage, theta + frame.omega_e * .000275f, bus);
        auto compare = [](float x) { return static_cast<uint16_t>(2000 * (1 - x) + .5f); };
        pending = {compare(duty[0]), compare(duty[1]), compare(duty[2])};
        peak = std::max(peak, std::hypot(motor.alpha, motor.beta));
        if (r.limits.coasting) ++pauses;
    }
};

void closed_loop(float goal, float bus, unsigned drive_ms = 600) {
    MotorRig rig(goal, bus, drive_ms);
    const auto& r = rig.r;
    const unsigned launch_ticks = drive_ms * 5;
    DiagnosticSummary summary;
    double first = 0, last = 0, min_speed = 1e3;
    for (unsigned i = 0; i < launch_ticks + 50000; ++i) {
        rig.step();
        if (i < launch_ticks) continue;
        const double measured_speed = r.encoder.velocity();
        summary.observe_hold(r.wheel.phase(), r.wheel.reference(), measured_speed);
        if (i < launch_ticks + 1250) first += measured_speed / 1250;
        if (i >= launch_ticks + 47500) last += measured_speed / 2500;
        min_speed = std::min(min_speed, (goal > 0 ? 1 : -1) * measured_speed);
    }
    const double n = std::max(1u, summary.tracking_samples);
    const double ripple = std::sqrt(std::max(0., summary.squared_error / n - std::pow(summary.speed_sum / n, 2)));
    std::printf("bus %.2f drive %u ms goal %+.1f: %.3f -> %.3f, std %.3f, ref %.3f, lost %d, hold %u, pauses %u, bad %u, peak %.3f A\n",
        bus, drive_ms, goal, first, last, ripple, summary.release_reference, summary.lost_hold,
        summary.tracking_samples, rig.pauses, rig.bad, rig.peak);
    std::fflush(stdout);
    assert(!summary.lost_hold && summary.tracking_samples >= 47500 && !rig.pauses && !rig.bad);
    assert(min_speed > .2 && rig.peak < .8 && ripple <= .35);
    assert(std::abs(first - goal) <= (std::abs(goal) < 10 ? .4 : .03 * std::abs(goal)));
    assert(std::abs(last - first) <= .05 * std::abs(first));
}

void startup_variations() {
    // Different rotor positions and inertia change the phase and amplitude
    // of the 12/14-per-turn disturbance. Exercise its passage through the
    // velocity loop bandwidth, including at 4x the nominal sensor noise.
    for (float speed : {25.f, 35.f, 40.f, 60.f, 100.f}) {
        for (float sign : {-1.f, 1.f}) for (unsigned j = 0; j < 8; ++j) {
            MotorRig rig(sign * speed, speed <= 60 ? 11.55f : 18.f);
            auto& r = rig.r;
            r.angle = r.origin = j * tau / 8;
            rig.motor.acceleration_per_amp = j % 2 ? 35000 : 46000;
            rig.noise = std::normal_distribution<float>(0, .016f);
            rig.gen.seed(173 + j);
            DiagnosticSummary summary;
            double first = 0;
            for (unsigned i = 0; i < 8000; ++i) {
                rig.step();
                if (i < 3000) continue;
                summary.observe_hold(r.wheel.phase(), r.wheel.reference(), r.encoder.velocity());
                if (i < 4250) first += r.encoder.velocity() / 1250.;
            }
            assert(!summary.lost_hold && summary.tracking_samples >= 4750 && !rig.pauses && !rig.bad);
            assert(std::abs(first - sign * speed) <= .03 * speed && rig.peak < .8);
            const double n = summary.tracking_samples;
            assert(summary.squared_error / n - std::pow(summary.speed_sum / n, 2) <= .35 * .35);
        }
    }
}

void disturbances() {
    for (const float sign : {1.f, -1.f}) {
        MotorRig rig(sign * 80, 18);
        auto& r = rig.r;
        for (int i = 0; i < 8000; ++i) rig.step();
        const float goal = r.wheel.reference();
        assert(sign * goal > 78 && r.ordinary.paused());
        // Drop a real ADC pair. The EKF must re-seed and the hand detector
        // must not turn a brief interval without a new command into a touch.
        rig.step(false);
        rig.step();
        assert(!r.valid);
        for (int i = 0; i < 1000; ++i) rig.step();
        assert(r.valid && r.wheel.reference() == goal);

        // At 80 rad/s select a saturated spring, then switch back while
        // still spinning. The old spring may not bleed into the first tick.
        rig.select(false);
        for (int i = 0; i < 45; ++i) {
            rig.step();
            assert(r.ordinary.paused() && r.request == 0);
        }
        assert(sign * rig.motor.speed > 65);
        rig.select(true);
        rig.step();
        assert(r.request == 0 && r.wheel.reference() == 0);
        for (int i = 0; i < 3000; ++i) {
            rig.step();
            assert(!r.limits.coasting && sign * rig.motor.speed < sign * goal + 2);
        }
        assert(sign * r.wheel.reference() > 50 && sign * r.wheel.reference() < sign * goal);
        assert(rig.peak < .8);

        // Use an actual bus step for the plant, observer and PWM. A low
        // command limit alone would leave the old duty at the wrong voltage.
        MotorRig dip(sign * 90, 18);
        for (int i = 0; i < 8000; ++i) dip.step();
        auto& d = dip.r;
        d.bus = 11.55f;
        dip.step();
        assert(d.limits.coasting && !d.request && !d.wheel.reference());
        for (int i = 0; i < 6000; ++i) {
            dip.step();
            if (d.limits.coasting) assert(d.request == 0 && d.wheel.reference() == 0);
            assert(std::abs(d.wheel.reference()) <= d.limits.max_hold_speed);
        }
        const float recaptured = sign * d.wheel.reference();
        assert(recaptured > 10 && recaptured < 64 && dip.pauses >= 150);
        d.bus = 18;
        for (int i = 0; i < 6000; ++i) dip.step();
        assert(d.limits.max_hold_speed == 100 && sign * d.wheel.reference() == recaptured);
        assert(dip.peak < .8 && std::abs(d.encoder.velocity() - d.wheel.reference()) < 1);
    }
}

void brief_voltage_dip() {
    // One 2 ms reading between adjacent USB trace rows. The diagnostic
    // guard sees it immediately. Independently exercise the production
    // response to the same measured supply, with no diagnostic shutdown.
    constexpr unsigned dip_tick = 3000 + 30600; // 6.12 s after release
    for (float speed : {60.f, 100.f}) for (float sign : {1.f, -1.f}) {
        const float normal = speed == 60 ? 11.55f : 18.f;
        const float low = speed == 60 ? 11.f : 16.f;
        MotorRig rig(sign * speed, normal);
        auto& r = rig.r;
        DiagnosticSummary diag;
        float old = 0, next = 0;
        for (unsigned i = 0; i < dip_tick + 5000; ++i) {
            r.bus = i >= dip_tick && i < dip_tick + 10 ? low : normal;
            if (i <= dip_tick) {
                const float w = FlywheelEnvelope::capacity(max_output_voltage(r.bus));
                diag.observe_bus(i * 200, r.bus, w);
                const char* fault = diagnostic_speed_guard(rig.finger, r.encoder.velocity(),
                                                         r.encoder.haptic_velocity(), w);
                if (i < dip_tick) assert(!fault);
                else {
                    assert(fault && std::strcmp(fault, "diagnostic_voltage_margin") == 0);
                    assert(diag.min_bus_us == dip_tick * 200 && diag.min_bus_voltage == low);
                    assert(diag.min_hold_speed == w && w < speed);
                    old = sign * r.wheel.reference();
                    assert(old > w && std::abs(speed - old) < .5f);
                }
            }
            rig.step();
            if (i < dip_tick) continue;
            if (i < dip_tick + 150) assert(r.limits.coasting);
            if (r.limits.coasting) {
                assert(r.limits.reason == FlywheelLimit::voltage && r.request == 0);
                assert(!r.wheel.reference() && !r.wheel.feedforward());
            }
            if (!next && r.wheel.reference()) {
                next = sign * r.wheel.reference();
                assert(next > 10 && next < old - 1 && next <= r.limits.max_hold_speed);
                assert(std::abs(next - sign * r.encoder.velocity()) < 1);
            }
            if (next) assert(sign * r.wheel.reference() == next);
        }
        assert(next && !rig.bad && rig.peak < .8 && !r.limits.coasting);
        assert(std::abs(r.encoder.velocity() - r.wheel.reference()) < 1);
        std::printf("2 ms dip at %+.0f rad/s: %.2f V, limit %.2f, coast %.1f ms, %.2f -> %.2f rad/s\n",
                    sign * speed, low, diag.min_hold_speed, rig.pauses * .2, sign * old, sign * next);
    }
}

void light_contact() {
    // Start at several electrical angles around the map fade and above
    // the ordinary cutoff. A 2 rad/s change over 15 ms is a light touch.
    for (float speed : {16.f, 20.f, 25.f, 40.f, 60.f, 100.f}) {
        for (float sign : {-1.f, 1.f}) for (float change : {-2.f, 2.f}) {
            if (speed + change > 100) continue;
            for (unsigned j = 0; j < 4; ++j) {
                MotorRig rig(sign * speed, speed <= 60 ? 11.55f : 18.f);
                auto& r = rig.r;
                r.origin = r.angle = j * tau / 4;
                rig.gen.seed(247 + j);
                for (int i = 0; i < 8000; ++i) {
                    rig.step();
                    if (i >= 4000) assert(!r.wheel.unloading() && r.wheel.phase() == track);
                }
                const double start = rig.motor.speed;
                const double next = r.wheel.reference() + sign * change;
                rig.motor.held = true;
                for (int i = 1; i <= 1700; ++i) {
                    rig.motor.speed = start + (next - start) * std::min(1., i / 75.);
                    rig.step();
                    if (i == 150) assert(r.wheel.feedback_weight() <= .5f);
                }
                rig.motor.held = false;
                for (int i = 0; i < 2500; ++i) rig.step();
                assert(std::abs(r.wheel.reference() - next) < .5f && rig.peak < .8);
            }
        }
    }
}

void hand_contact() {
    for (float sign : {-1.f, 1.f}) {
        MotorRig rig(80 * sign, 18);
        auto& r = rig.r;
        auto& motor = rig.motor;
        auto run = [&](int ticks) {
            for (int i = 0; i < ticks; ++i) rig.step();
        };
        auto move = [&](float speed, int ticks) {
            motor.held = true;
            const double start = motor.speed;
            for (int i = 1; i <= ticks; ++i) {
                motor.speed = start + (speed - start) * i / ticks;
                rig.step();
            }
        };
        run(8000);
        // A firm contact determines the mechanical motion; the windings
        // and the delayed PWM still follow their own dynamics throughout.
        for (float speed : {82.f, 80.f, 85.f, 72.f}) {
            move(sign * speed, 75);
            run(75);
            assert(r.wheel.feedback_weight() <= .5f);
            run(1600);
            motor.held = false;
            run(2500);
            assert(std::abs(sign * r.wheel.reference() - speed) < .5f);
        }
        move(-sign * 65, 250);
        assert(r.wheel.reference() * sign <= 0);
        run(1800);
        motor.held = false;
        run(2000);
        assert(std::abs(sign * r.wheel.reference() + 65) < .5f);

        move(-sign * 115, 500);
        run(300);
        assert(r.limits.coasting && r.request == 0 && r.wheel.reference() == 0);
        motor.held = false;
        run(5000);
        assert(!r.limits.coasting && -sign * r.wheel.reference() > 25 &&
               -sign * r.wheel.reference() <= 100);
        move(0, 150);
        run(50);
        assert(r.wheel.reference() == 0 && r.wheel.feedforward() == 0 && r.request == 0);
        run(1000);
        motor.held = false;
        for (int i = 0; i < 3000; ++i) {
            rig.step();
            assert(r.wheel.reference() == 0);
        }
        assert(std::abs(r.encoder.velocity()) < .3f && r.request == 0 && rig.peak < .8);
    }
}
}

int main() {
    limits_test();
    gestures_test();
    disturbances();
    brief_voltage_dip();
    light_contact();
    hand_contact();
    startup_variations();
    for (float speed : {2.f, 5.f, 10.f, 25.f, 40.f, 60.f, 75.f, 80.f, 90.f, 100.f})
        for (float sign : {1.f, -1.f}) closed_loop(sign * speed, speed <= 60 ? 11.55f : 18.f);
    // End contact at peak acceleration, with no steady-speed dwell.
    for (float speed : {25.f, 40.f, 60.f, 80.f, 100.f})
        for (float sign : {1.f, -1.f}) closed_loop(sign * speed, speed <= 60 ? 11.55f : 18.f, 250);
}
