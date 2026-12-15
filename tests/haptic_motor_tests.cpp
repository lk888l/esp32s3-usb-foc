#include "current_observer.hpp"
#include "reference_modes.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>

// Closed-loop regression, not a calibration model. An independent spring
// pushes a quantized 7-pole-pair rotor against a detent or through a snap.
// Include PWM latency, non-simultaneous phase reads and encoder decimation.
namespace {
using namespace knob;
constexpr float carrier = 50e-6f, dt = 4 * carrier, bus = 11.52f;
constexpr float limit = .8f, volts = 4.32f, origin = 2.f, zero = 1.803f;
constexpr float kp = 3, ki = 60;
constexpr CarrierCompare low{2000, 2000, 2000};

struct Plant {
    float theta = origin, omega = 0, alpha = 0, beta = 0;
    uint32_t seed = 90;

    void advance(CarrierCompare duty, float offset, float stiffness, float acceleration) {
        const auto rotor = park_frame(-7 * theta - zero);
        const float va = (int(duty.b) + duty.c - 2 * int(duty.a)) * (bus / 6000);
        const float vb = (int(duty.c) - int(duty.b)) * (bus * .57735027f / 2000);
        constexpr float r = 8.9f, l = .0012f, scale = carrier / (l + .5f * carrier * r);
        const float emf = -.0064f * 7 * omega;
        alpha += scale * (va + emf * rotor.s - r * alpha);
        beta += scale * (vb - emf * rotor.c - r * beta);

        // External torques expressed in equivalent A, independent of the
        // controller's torque command. Acceleration is in rad/s^2 per A.
        const float hand = std::clamp(stiffness * (origin + offset - theta) - .003f * omega,
                                      -.68f, .68f);
        const float drag = .0045f * std::tanh(omega / .6f) + .0005f * omega;
        const float cogging = .018f * std::sin(42 * theta);
        omega += carrier * acceleration * (hand - rotor.project(alpha, beta).q - drag - cogging);
        theta += carrier * omega;
    }

    float sample(unsigned phase) {
        seed = 1664525u * seed + 1013904223u;
        const float noise = (float(seed >> 16) / 65536.f - .5f) * .050f;
        const float current = phase == 0 ? alpha : -.5f * alpha + (phase == 1 ? .8660254f : -.8660254f) * beta;
        return current + noise;
    }
};

void hold(bool toggle, bool cross, int direction, float stiffness, float acceleration) {
    const int preset = toggle ? 4 : 8;
    auto ref = default_reference_config(preset);
    ref.position = toggle ? int(direction > 0) : 8;
    ref.strength = toggle ? 5 : 20;
    ref.width = tau / (toggle ? 6 : 36);
    ref.snap = .55f;
    ref.damping = .003f;
    ref.click_enabled = false;
    assert(!validate_reference_config(ref, preset));

    Plant rig;
    AngleTracker enc;
    ReferenceHaptics haptic;
    CurrentObserver observer;
    observer.set_noise({.016f, .018f, .025f});
    CurrentLoop pi;
    CurrentLimiter fold;
    fold.reset(limit);
    HapticSpeedLimiter speed;
    speed.reset();
    WindingFeedforward winding;
    CurrentFeedback recovery;
    CarrierCompare duty = low, queued = low;
    constexpr float encoder_count = tau / 16384;
    // Compensate the approximate preload at the spring current plateau.
    const float goal = direction * ((cross ? .655f : .505f) * ref.width + .46f / stiffness);
    float lo = 10, hi = -10, speed2 = 0, effort = 0;
    int previous = ref.position, transitions = 0;
    for (uint32_t n = 0; n < 3400; ++n) {
        const float x = std::clamp((n * dt - .04f) / .250f, 0.f, 1.f);
        const float offset = goal * x * x * (3 - 2 * x);
        if (!(n % 2)) {
            const float angle = std::round(rig.theta / encoder_count) * encoder_count;
            assert(enc.update(wrap(angle), 2 * dt));
        }
        if (!n) haptic.reset(enc.angle(), preset, ref);
        const float v = enc.haptic_velocity(), we = -7 * v;
        const float age = (n % 2) * dt + .00014f;
        const float electrical = wrap(-7 * enc.wrapped_angle() - zero + we * (age - .00010f));
        const uint8_t p = n % 3, q = (p + 1) % 3;
        rig.advance(duty, offset, stiffness, acceleration);
        const float a = rig.sample(p);
        rig.advance(duty, offset, stiffness, acceleration);
        const float b = rig.sample(q);
        rig.advance(duty, offset, stiffness, acceleration);
        rig.advance(queued, offset, stiffness, acceleration);
        const CurrentFrame frame{n * 200 + 25, n * 4, 50, {p, q}, {a, b}, bus, we,
                                 park_frame(electrical), duty, duty, queued};
        const auto estimate = observer.step(frame);
        const bool tracked = estimate.result == ObserverResult::tracked;
        std::array<float, 3> amps{};
        amps[p] = a;
        amps[q] = b;
        amps[3 - p - q] = -a - b;
        const auto measured = park(amps, frame.rotor);

        const float position = enc.haptic_angle(age);
        auto response = WindingFeedforward::response(ref.strength, ref.width, limit, volts,
            enc.detent_speed(), v, enc.damping_velocity(), enc.reversal_speed());
        response.positive_speed = enc.positive_speed();
        response.negative_speed = enc.negative_speed();
        response.angle_lead = position - enc.angle();
        if (tracked) response.ripple_damping -= winding.reversal_damping();
        const float request = haptic.step(preset, ref, position, v, dt, limit, response);
        const float cmd = speed.step(request, enc.velocity(), limit, dt);
        const float peak = std::max({std::abs(a), std::abs(b), std::abs(a + b)});
        const Dq target{0, fold.step(-cmd, measured, peak, limit, dt)};
        const auto fb = recovery.step(estimate, kp, target, measured, fold.limited() ? 0 : fold.capacity(), we);
        assert(!fb.zero);
        auto ff = winding.step(target, fb.gain, tracked);
        ff.q += speed.scale() * winding.back_emf(we, dt);
        if (tracked) pi.unwind_emf(winding.emf_release());
        if (estimate.valid()) {
            ff.d += fb.gain * (measured.d - estimate.dq.d);
            ff.q += fb.gain * (measured.q - estimate.dq.q);
        }
        const auto voltage = pi.step({-measured.d, target.q - measured.q}, dt, fb.gain, ki, volts, ff);
        const auto pwm = svpwm(voltage, wrap(electrical + .000277f * we), bus);
        auto compare = [](float v) { return uint16_t((1 - v) * 2000 + .5f); };
        duty = queued;
        queued = {compare(pwm[0]), compare(pwm[1]), compare(pwm[2])};

        if (haptic.position() != previous) {
            previous = haptic.position();
            ++transitions;
        }
        if (n >= 2200) { // Check the final 240 ms, after the push has stopped.
            assert(previous == ref.position - (cross ? direction : 0));
            lo = std::min(lo, rig.theta);
            hi = std::max(hi, rig.theta);
            speed2 += rig.omega * rig.omega;
            effort += direction * target.q;
        }
    }
    assert(transitions == int(cross));
    assert(hi - lo < tau / 360);
    assert(speed2 / 1200 < .5f * .5f);
    if (!cross) assert(effort / 1200 > .40f); // Quiet by damping, not by dropping holding torque.
}
} // namespace

int main() {
    for (bool toggle : {false, true})
        for (bool cross : {false, true})
            for (int direction : {-1, 1})
                for (float stiffness : {4.f, 6.f})
                    for (float acceleration : {8000.f, 20000.f})
                        hold(toggle, cross, direction, stiffness, acceleration);
}
