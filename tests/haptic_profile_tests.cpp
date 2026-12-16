#include "control.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using namespace knob;

static bool near(float a, float b, float tolerance = 1e-5f) {
    return std::abs(a - b) <= tolerance;
}

static void snap_tracks_position() {
    for (float width : {pi / 180, pi / 18, pi / 6})
        for (float snap : {.5f, .55f, .75f, 1.0f})
            for (float direction : {-1.0f, 1.0f}) {
                Config c; c.width = width; c.snap = snap;
                c.strength = 1; c.damping = 0;
                Haptics h; h.reset(0);
                const float at_four_tenths = direction * h.step(c, direction * width * .4f, 0);
                const float before_midpoint = direction * h.step(c, direction * width * .49f, 0);
                assert(before_midpoint < at_four_tenths);
                assert(h.position() == 0);
                h.reset(0);
                float previous = 0;
                // Slow approach is one continuous restoring ramp. The old
                // profile peaked at 0.4 pitch and vanished before the snap.
                constexpr int points = 2000;
                for (int n = 1; n < points; ++n) {
                    const float angle = direction * width * snap * n / points;
                    const float opposing = direction * h.step(c, angle, 0);
                    assert(h.position() == 0);
                    assert(opposing <= previous + 1e-6f);
                    assert(previous - opposing <= width * snap / points + 2e-6f);
                    previous = opposing;
                }
                const float threshold = direction * width * snap;
                const float before = h.step(c, threshold, 0);
                assert(h.position() == 0); // Exact threshold is not a crossing.
                assert(before * direction < 0);
                const float after = h.step(c, threshold + direction * width * .0001f, 0);
                assert(h.position() == static_cast<int>(direction));
                assert(after * direction >= 0); // snap=1 lands in the center dead zone.
                assert((after - before) * direction > 0);
                assert(near(h.sub_position(c, threshold), direction * (snap - 1)));

                if (snap > .5f) {
                    // Returning across the forward threshold cannot bounce
                    // the logical center back or insert another force kick.
                    h.step(c, threshold - direction * width * .0001f, 0);
                    assert(h.position() == static_cast<int>(direction));
                    const float reverse = direction * width * (1 - snap);
                    h.step(c, reverse + direction * width * .0001f, 0);
                    assert(h.position() == static_cast<int>(direction));
                    const float returned = h.step(c, reverse - direction * width * .0001f, 0);
                    assert(h.position() == 0);
                    assert(returned * direction <= 0);
                }
            }
}

static void dead_zone_and_damping() {
    for (float width : {pi / 180, pi / 18, pi / 6})
        for (float direction : {-1.0f, 1.0f}) {
            Config c; c.width = width; c.strength = 2; c.damping = .003f;
            const float dead_zone = std::min(width * .2f, pi / 180);
            Haptics h; h.reset(0);
            for (float speed : {0.0f, .01f, .05f}) {
                assert(h.step(c, direction * dead_zone * .99f, direction * speed) == 0);
                assert(h.position() == 0);
            }
            // The reference keeps damping throughout a moving detent, even
            // at its center; only near-stationary center intent is quieted.
            for (float speed : {.051f, 1.0f, 5.0f}) {
                const float damped = h.step(c, direction * dead_zone * .5f, direction * speed);
                assert(near(damped, -direction * c.damping * speed));
            }
            const float outside = direction * (dead_zone + 1e-6f);
            const float tiny = h.step(c, outside, 0);
            assert(tiny * direction < 0 && std::abs(tiny) < 1e-5f);
            // No current-amplitude deadband may swallow a small restoring request.
            assert(near(tiny, -direction * c.strength * 1e-6f, 1e-8f));
            assert(h.step(c, 0, 0) == 0);
        }
}

static void exact_multi_detent_boundaries() {
    for (float snap : {.5f, .75f, 1.0f})
        for (int steps : {1, 4, 16})
            for (float direction : {-1.0f, 1.0f}) {
                Config c; c.width = .125f; c.snap = snap; c.damping = 0;
                Haptics h; h.reset(0);
                // Binary-exact geometry isolates strict > behavior from
                // rounding. 1+floor(excess/width) incorrectly advanced twice.
                const float threshold = direction * (steps + snap) * c.width;
                h.step(c, threshold, 0);
                assert(h.position() == static_cast<int>(direction) * steps);
                assert(h.sub_position(c, threshold) == direction * snap);
                const float beyond = std::nextafter(threshold,
                    direction * std::numeric_limits<float>::infinity());
                h.step(c, beyond, 0);
                assert(h.position() == static_cast<int>(direction) * (steps + 1));
                assert(std::abs(h.sub_position(c, beyond)) <= snap);
            }
}

static void detents_dissipate_work() {
    for (float width : {pi / 180, pi / 18, pi / 6})
        for (float snap : {.5f, .55f, .75f, 1.0f})
            for (float direction : {-1.0f, 1.0f}) {
                Config c; c.width = width; c.snap = snap; c.damping = 0;
                c.strength = 10; c.current_limit = .8f;
                Haptics h; h.reset(0);
                double work = 0;
                constexpr int points = 20000;
                for (int n = 0; n <= points; ++n) {
                    const float target = h.step(c, direction * width * n / points, 0);
                    assert(std::abs(target) <= c.current_limit);
                    work += target * direction * width / points;
                }
                // Hysteresis intentionally dissipates energy. Requiring the
                // old periodic curve's zero work would erase the snap again.
                const float integration_error = 3 * c.current_limit * width / points;
                assert(work <= integration_error);
                if (snap == .5f) assert(std::abs(work) <= integration_error);
                else assert(work < -integration_error);
            }
}

static void bounded_detents_and_tuning() {
    for (float direction : {-1.0f, 1.0f}) {
        Config c; c.mode = Mode::bounded; c.min_position = -2; c.max_position = 2;
        c.width = .125f; c.strength = 2; c.damping = 0;
        Haptics bounded, unbounded; bounded.reset(0); unbounded.reset(0);
        Config free_detents = c; free_detents.mode = Mode::detents;
        for (float unit : {.2f, .4f, .54f, .56f, .7f, 1.0f, 1.4f, 1.6f, 1.9f}) {
            const float angle = direction * unit * c.width;
            assert(near(bounded.step(c, angle, 0), unbounded.step(free_detents, angle, 0)));
            assert(bounded.position() == unbounded.position());
        }
        assert(bounded.step(c, direction * 3 * c.width, 0) * direction < 0);
        assert(bounded.position() == static_cast<int>(direction) * 2);
        assert(bounded.step(c, direction * 4 * c.width, 0) * direction < 0);
        assert(bounded.position() == static_cast<int>(direction) * 2);
        assert(bounded.step(c, direction * 2 * c.width, 0) == 0);

        Haptics h; h.reset(0);
        const float held_angle = direction * c.width * .4f;
        const float before = h.step(c, held_angle, 0);
        Config next = c; next.strength *= .5f;
        h.reconfigure(c, next, held_angle);
        assert(h.position() == 0);
        assert(near(h.step(next, held_angle, 0), before * .5f));
        assert(near(h.sub_position(next, held_angle), direction * .4f));
    }
}

static void assist_limits_and_current_range() {
    for (float direction : {-1.0f, 1.0f}) {
        Config c; c.damping = 0; c.current_limit = .8f;
        Haptics h; h.reset(0);
        assert(h.step(c, direction * .4f * c.width, direction * 30) * direction < -.7f);
        assert(near(h.step(c, direction * .6f * c.width, direction * 30), 0));
        const float full = h.step(c, direction * .6f * c.width, 0);
        assert(full * direction > .7f);
        for (float speed : {.1f, 5.0f, detent_assist_fade_start})
            assert(near(h.step(c, direction * .6f * c.width, direction * speed), full));
        const float halfway = (detent_assist_fade_start + detent_assist_cutoff) * .5f;
        assert(near(h.step(c, direction * .6f * c.width, direction * halfway), full * .5f));
        assert(near(h.step(c, direction * .6f * c.width, direction * detent_assist_cutoff), 0));

        c.current_limit = max_motor_current; c.strength = 100;
        assert(validate(c) == nullptr);
        h.reset(0);
        assert(near(h.step(c, direction * .4f * c.width, direction * 5), -direction * max_motor_current));
        assert(near(h.step(c, direction * .6f * c.width, direction * 5), direction * max_motor_current));
        assert(h.step(c, direction * c.width, direction * 5) == 0);
    }
}

static void quantized_slow_motion_pipeline() {
    // Production order with 14-bit encoder samples at 2.5 kHz and haptics at
    // 5 kHz. A slow hand turn must preserve the snap through prediction and
    // current limiting, including the angle wrap in either direction.
    constexpr float dt = .0002f, code = tau / 16384;
    for (float width : {pi / 180, pi / 18})
        for (float speed : {.05f, .5f, 5.0f})
            for (float direction : {-1.0f, 1.0f}) {
                Config c; c.width = width; c.damping = .003f;
                AngleTracker angle; assert(angle.update(0, dt));
                Haptics h; h.reset(0);
                HapticSpeedLimiter speed_limit;
                CurrentLimiter current; current.reset(c.current_limit);
                int previous_position = 0, crossings = 0;
                float previous_target = 0;
                const int iterations = static_cast<int>(3 * width / (speed * dt));
                for (int n = 1; n <= iterations; ++n) {
                    if (n % 2 == 0) {
                        const float measured = std::round(direction * speed * n * dt / code) * code;
                        assert(angle.update(wrap(measured), 2 * dt));
                    }
                    const float request = h.step(c, angle.haptic_angle(.0005f), angle.haptic_velocity());
                    const float faded = speed_limit.step(request, angle.velocity(), c.current_limit, dt);
                    const float target = current.step(faded, {}, 0, c.current_limit, dt);
                    assert(near(target, request));
                    assert(!speed_limit.paused() && !speed_limit.limited());
                    if (h.position() != previous_position) {
                        assert(h.position() - previous_position == static_cast<int>(direction));
                        assert(previous_target * direction < 0);
                        assert(target * direction > 0);
                        ++crossings;
                    } else {
                        // Include the 5 rad/s encoder step and predictor
                        // startup; a full-current kick must require a snap.
                        assert(std::abs(target - previous_target) < .08f);
                    }
                    previous_position = h.position(); previous_target = target;
                }
                assert(crossings == 3);
            }
}

static void high_strength_preserves_geometry_and_current_limit() {
    for (float width : {pi / 180, pi / 18})
        for (float snap : {.55f, .75f})
            for (float limit : {.02f, .8f, max_motor_current})
                for (float direction : {-1.0f, 1.0f}) {
                    Config c; c.strength = 1000; c.width = width; c.snap = snap;
                    c.current_limit = limit; c.damping = 0;
                    assert(validate(c) == nullptr);
                    Haptics h; h.reset(0);
                    const float dead_zone = std::min(width * .2f, pi / 180);
                    assert(h.step(c, direction * dead_zone * .99f, 0) == 0);
                    const float just_outside = direction * (dead_zone + 1e-7f);
                    const float tiny = h.step(c, just_outside, 0);
                    assert(tiny * direction < 0 && std::abs(tiny) < .0002f);
                    const float threshold = direction * width * snap;
                    assert(near(h.step(c, threshold, 0), -direction * limit));
                    assert(h.position() == 0);
                    const float after = h.step(c, threshold + direction * width * .0001f, 0);
                    assert(h.position() == static_cast<int>(direction));
                    assert(after * direction > 0 && std::abs(after) <= limit);
                    assert(h.step(c, direction * width, 0) == 0);
                    h.reset(0);
                    for (int n = 0; n <= 1000; ++n) {
                        const float target = h.step(c, direction * width * 3 * n / 1000, 0);
                        assert(std::abs(target) <= limit);
                    }
                }
}

static void fast_winding_detents() {
    Config c;
    c.current_limit = .8f;
    c.strength = 20;
    c.damping = .003f;
    Haptics h;
    const auto stationary = winding_detent_response(c.strength, c.current_limit, 0, 0, 0);
    assert(near(stationary.current_limit, c.current_limit));
    assert(near(stationary.strength_limit, max_haptic_strength, .0001f));
    assert(h.step(c, 0, 0, stationary) == 0);
    // A narrower, softer central ramp must not flatten the outer spring.
    constexpr float degree = pi / 180;
    assert(h.step(c, .1f * degree, 0, stationary) == 0);
    assert(near(h.step(c, degree, 0, stationary), -3.5f * .8f * degree));
    assert(near(h.step(c, 2 * degree, 0, stationary), -20 * degree));
    assert(near(h.step(c, 2 * degree, 0), -20 * degree));
    c.strength = 0;
    assert(near(h.step(c, degree, 1, stationary), -c.damping));
    c.strength = 20;
    for (float sign : {-1.f, 1.f}) {
        const auto gentle = winding_detent_response(c.strength, c.current_limit, 2 * sign, 2 * sign, 2 * sign);
        assert(near(h.step(c, .45f * sign * c.width, 2 * sign, gentle), -sign * c.current_limit));
        assert(near(h.step(c, 0, 2 * sign, gentle), -sign * 2 * gentle.damping_floor));
        c.damping = .03f;
        assert(near(h.step(c, 0, 2 * sign, gentle), -sign * 2 * c.damping));
        c.damping = .003f;
        for (float limit : {.1f, .35f, .8f, max_motor_current}) {
            float previous = limit;
            for (int n = 0; n <= 600; ++n) {
                const float speed = n * .1f * sign;
                const auto accel = winding_detent_response(c.strength, limit, 0, speed, speed);
                const auto brake = winding_detent_response(c.strength, limit, speed, 0, 0);
                assert(near(accel.current_limit, brake.current_limit));
                assert(accel.strength_limit >= 24);
                assert(accel.damping_floor >= .006f && accel.damping_floor <= .01501f);
                assert(accel.current_limit <= previous + 1e-6f);
                if (n <= 50) assert(near(accel.current_limit, limit));
                if (n == 150) assert(near(accel.current_limit, std::min(.35f, limit)));
                if (n >= 230) assert(near(accel.current_limit, std::min(.22f, limit)));
                previous = accel.current_limit;
            }
        }
        // Crossing, coasting while muted and reversing should advance the
        // same lattice with or without the winding response.
        Haptics baseline, guarded;
        HapticSpeedLimiter speed_gate;
        float angle = 0;
        for (float speed : {30.f, 55.f, -26.f, 0.f}) {
            const float velocity = sign * speed;
            const auto response = winding_detent_response(c.strength, c.current_limit, velocity, velocity, velocity);
            for (int n = 0; n < 3000; ++n) {
                if (n % 2 == 0) angle += velocity * .0004f;
                baseline.step(c, angle, velocity);
                const float request = guarded.step(c, angle, velocity, response);
                assert(guarded.position() == baseline.position());
                assert(near(guarded.sub_position(c, angle), baseline.sub_position(c, angle)));
                assert(std::abs(request) <= response.current_limit);
                if (std::abs(speed) >= 25) assert(request * velocity <= 0);
                speed_gate.step(request, velocity, c.current_limit, .0002f);
            }
            if (speed == 55 || speed == -26) assert(speed_gate.paused() && speed_gate.scale() == 0);
        }
        assert(!speed_gate.paused() && speed_gate.scale() == 1);
    }
    // Fast impacts must not bypass the envelope through a spring or endstop.
    const auto fast = winding_detent_response(20, .8f, 30, 30, 30);
    for (Mode mode : {Mode::free, Mode::spring, Mode::bounded}) {
        c.mode = mode;
        c.max_position = 0; c.min_position = -1;
        h.reset(0);
        if (mode == Mode::free) assert(near(h.step(c, .05f, 30, fast), h.step(c, .05f, 30)));
        else assert(near(h.step(c, .05f, 30, fast), -.22f));
    }
}

static void fast_reversal_in_one_detent() {
    // Unloaded 22008, approximately 90 Hz, +/- 0.05 rad. A signed low-pass
    // velocity alone crosses zero twice a cycle and can restore full current.
    AngleTracker encoder;
    Haptics h;
    Config c;
    c.strength = 100; c.current_limit = .8f;
    constexpr float dt = .0004f;
    int reversals = 0;
    for (int i = 0; i < 400; ++i) {
        const float angle = .05f * std::sin(90 * tau * i * dt);
        assert(encoder.update(wrap(angle), dt));
        const float v = encoder.haptic_velocity();
        const auto response = winding_detent_response(c.strength, c.current_limit,
            encoder.detent_speed(), v, encoder.sample_velocity());
        const float target = h.step(c, encoder.angle(), v, response);
        assert(h.position() == 0);
        if (i < 25) continue;
        if (std::abs(v) < 5 && std::abs(encoder.velocity()) < 5) ++reversals;
        assert(encoder.detent_speed() >= 15);
        assert(near(response.strength_limit, 24));
        assert(std::abs(target) <= .35001f);
        assert(std::abs(response.damping_correction()) <= .06001f);
    }
    assert(reversals > 5);
    for (int n = 0; n < 600; ++n) assert(encoder.update(0, dt));
    const auto still = winding_detent_response(c.strength, c.current_limit,
        encoder.detent_speed(), encoder.haptic_velocity(), encoder.sample_velocity());
    assert(near(still.current_limit, c.current_limit));
    assert(still.strength_limit >= c.strength);
    assert(near(h.step(c, 2 * pi / 180, 0, still), -.8f));
    encoder.reset();
    assert(encoder.detent_speed() == 0 && encoder.sample_velocity() == 0);
}

static void guarded_detent_response() {
    const float dt = .0002f;
    Config c;
    Haptics h;
    c.strength = 20;
    c.snap = .55f;
    c.current_limit = .8f;
    const auto pitch = pi / 180.f;
    const auto fine = winding_detent_response(60, .5f, 0, 0, 0, 0, pitch);
    const auto coarse = winding_detent_response(60, .5f, 0, 0, 0, 0, 10 * pitch);
    assert(fine.strength_limit > 0 && fine.strength_limit < 60 && coarse.strength_limit >= 60);
    for (float sign : {-1.f, 1.f}) {
        h.reset(0);
        auto r = winding_detent_response(c.strength, .5f, 2, 2 * sign, 2 * sign);
        r.angle_lead = .02f * sign * c.width;
        h.step(c, sign * c.width * .56f, 2 * sign, r, dt);
        assert(h.position() == 0);
        r.angle_lead = 0;
        const auto first = h.step(c, sign * c.width * .56f, 2 * sign, r, dt);
        assert(h.position() == sign && near(first, -2 * sign * r.damping_floor));
        r.spring_limit = .45f;
        const float offset = sign * .5f * c.width;
        const auto outward = sign * detent_current(offset, 2 * sign, c.width, c.strength, c.damping, r);
        const auto returning = sign * detent_current(offset, -2 * sign, c.width, c.strength, c.damping, r);
        assert(outward < -.45f && returning > -.45f);
        assert(near(endstop_current(.03f, 3, c.width, 0, 0, .01f, r), 0));
    }
    AngleTracker tracker;
    assert(tracker.update(0, .0004f));
    for (int n = 0; n < 100; ++n) assert(tracker.update(.001f * (n + 1), .0004f));
    assert(tracker.reversal_speed() == 0);
    for (int n = 0; n < 8; ++n) assert(tracker.update(.1f - .001f * (n + 1), .0004f));
    assert(tracker.reversal_speed() > 2);
    auto rev = winding_detent_response(60, .5f, tracker.detent_speed(), tracker.haptic_velocity(),
        tracker.damping_velocity(), tracker.reversal_speed(), pitch);
    assert(rev.strength_limit < fine.strength_limit);
    for (int n = 0; n < 2000; ++n) assert(tracker.update(.092f, .0004f));
    assert(tracker.detent_speed() < .00001f && tracker.reversal_speed() < .00001f);
}
static void muted_endstop_release() {
    constexpr float dt = .0002f;
    for (int sign : {-1, 1}) {
        HapticSpeedLimiter gate;
        for (int i = 0; i < 200; ++i) {
            assert(!gate.resuming(sign * 50, dt));
            gate.step(.25f, sign * 50, .5f, dt);
        }
        assert(gate.paused() && gate.scale() == 0);
        for (int i = 0; i < 120; ++i) {
            assert(!gate.resuming(0, dt));
            gate.step(.25f, 0, .5f, dt);
        }
        gate.step(.25f, sign * 6, .5f, dt);
        int transitions = 0;
        for (int i = 0; i < 300; ++i) {
            const bool ready = gate.resuming(0, dt);
            const bool before = gate.paused();
            const float command = gate.step(.25f, 0, .5f, dt);
            assert(ready == (before && !gate.paused()));
            if (ready) {
                assert(i >= 149 && command > 0 && command < .001f);
                ++transitions;
            }
        }
        assert(transitions == 1);
        Config c;
        c.mode = Mode::bounded;
        const int endpoint = sign > 0 ? c.max_position : c.min_position;
        Haptics h;
        h.reset(.125f, endpoint);
        const float far = .125f + sign * (3 * tau + .053f);
        assert(h.release_endstop(c, far) == 3);
        assert(h.position() == endpoint);
        assert(near(h.sub_position(c, far) * c.width, sign * .053f));
        assert(h.release_endstop(c, far) == 0);
        h.reset(0, endpoint);
        for (auto m : {Mode::spring, Mode::free, Mode::detents}) {
            c.mode = m;
            assert(h.release_endstop(c, far) == 0);
        }
    }
}
static void terminal_detent_stiffness() {
    auto response = winding_detent_response(5, .5f, 0, 0, 0, 0, pi / 3);
    for (float sign : {-1.f, 1.f}) {
        auto wall = [&](float x, float k, float pitch) {
            return -sign * endstop_current(sign*x, 0, pitch, k, .04f, .003f, response);
        };
        assert(near(wall(.003f, 8, pi/3), .0075f));
        assert(near(wall(.003f, 1.5f, pi/3), .0045f));
        assert(near(wall(.018f, 8, pi/3), .144f));
        assert(near(wall(.004f, 8, pi/180), .032f));
        float last = 0;
        for (int j = 1; j <= 300; ++j) {
            const float x = j * .0001f;
            const float force = wall(x, 8, pi/3);
            assert(force >= last && force <= 8*x + 1e-6f && force-last < .002f);
            last = force;
        }
        response.center_strength = 0;
        assert(near(wall(.003f, 8, pi/3), .024f));
        response.center_strength = 1.25f;
    }
}
static void capture_cannot_hold_a_reversed_or_zero_request() {
    DetentCapture capture;
    DetentResponse r;
    r.shaped = true;
    r.ripple_reduction = .88f;
    constexpr float dt = .0002f;
    for (float sign : {-1.f, 1.f}) {
        for (int i = 0; i < 2000; ++i) capture.stabilize(sign * .08f, r, dt);
        for (float value : {.005f, 0.f, -.001f, -.05f, -.1f, -.2f}) {
            const float x = capture.stabilize(sign * value, r, dt);
            assert(std::abs(x - sign * value) <= .04001f);
            assert(value == 0 ? x == 0 : x * sign * value > 0);
        }
        capture.update(r, true, dt);
        assert(r.capture == 0);
        assert(std::abs(capture.stabilize(.01f, r, dt)) < .002f);
        capture.reset();
        capture.update(r, false, dt);
        assert(r.capture == 1);
    }
}
static void sustained_load_reversal() {
    constexpr float dt = .0002f, pitch = pi / 18;
    for (float s : {-1.f, 1.f}) {
        auto low = winding_detent_response(20, .5f, 2, s, s, 2, pitch);
        const auto fast = winding_detent_response(20, .5f, 9, s, s, 2.5f, pitch);
        const auto fine = winding_detent_response(60, .5f, 2, s, s, 2, pi / 180);
        assert(near(low.strength_limit, 20) && fast.strength_limit < 6 && fine.strength_limit < 7);
        DetentCapture capture;
        auto high = winding_detent_response(100, .5f, 0, 0, 0, 0, pitch);
        capture.update(high, false, dt);
        assert(high.strength_limit >= 100);
        capture.update(low, false, dt);
        capture.update(high, false, dt);
        assert(near(high.strength_limit, 20));
        auto fresh = winding_detent_response(100, .5f, 0, 0, 0, 0, pitch);
        capture.update(fresh, false, dt, true);
        assert(fresh.strength_limit >= 100);
        // Avoid a new kick while velocity is briefly zero but the grip
        // remains off center. A departure from rest keeps the full spring.
        auto returning = fresh;
        returning.positive_speed = s > 0 ? 6.f : 0.f;
        returning.negative_speed = s < 0 ? 6.f : 0.f;
        assert(near(detent_current(-s * .07f, 0, pitch, 20, .003f, returning), s * .22f));
        assert(near(detent_current(-s * .07f, 0, pitch, 20, .003f, fresh), s * .5f));
        low.ripple_damping = 0;
        float held = 0;
        for (int i = 0; i < 1500; ++i) held = capture.stabilize(s * .36f, low, dt);
        assert(near(held, s * .36f));
        for (float correction : {-.14f, .14f}) {
            low.ripple_damping = correction;
            for (float y : {-.001f, .001f, -.22f, .22f, 0.f}) {
                const float u = capture.stabilize(s * y, low, dt);
                assert(y == 0 ? u == 0 : u * y * s > 0);
                assert(std::abs(u) <= 3 * std::abs(y) && std::abs(u) >= .119f * std::abs(y));
            }
        }
    }
}
static void spring_reversal_at_center() {
    Config c;
    c.mode = Mode::spring;
    c.strength = 20;
    Haptics spring;
    spring.reset(0);
    DetentResponse r;
    r.shaped = true;
    r.spring_limit = .45f;
    r.positive_speed = 1;
    assert(near(spring.step(c, .005f, 0, r), -.1f)); // one-way return
    r.negative_speed = 1;
    assert(near(spring.step(c, .005f, 0, r), -.0275f));
    assert(near(spring.step(c, -.005f, 0, r), .0275f));
    assert(near(spring.step(c, 0, 0, r), 0));
    assert(near(spring.step(c, .06f, 0, r),
                endstop_current(.06f, 0, c.width, c.strength, .04f, .04f, r)));
    assert(near(spring.step(c, .005f, 0), -.1f)); // no change to raw control
    spring.step(c, .005f, 0, r);
    r.positive_speed = r.negative_speed = 0;
    for (int i = 0; i < 1500; ++i) spring.step(c, .005f, 0, r);
    assert(near(spring.step(c, .005f, 0, r), -.1f));
    assert(spring.position() == 0);
}
static void quiet_output_and_immediate_targets() {
    Config elastic; elastic.mode = Mode::spring; elastic.damping = .003f;
    Haptics spring; spring.reset(0);
    assert(near(spring.step(elastic, 0, 5), -elastic_min_damping * 5));
    elastic.mode = Mode::detents; spring.reset(0);
    assert(near(spring.step(elastic, 0, 5), -elastic.damping * 5));
    // The elastic minimum damping must not leak into ordinary detents.
    QuietOutput quiet;
    for (int n = 0; n < 200; ++n) quiet.step(true, .1f, .0002f);
    assert(quiet.step(true, .1f, .0002f));
    assert(quiet.step(true, .5f, .0002f));
    assert(!quiet.step(false, 0, .0002f)); // Any nonzero intent resumes now.
    for (int n = 0; n < 200; ++n) quiet.step(true, 0, .0002f);
    assert(!quiet.step(true, 1, .0002f));
    for (int n = 0; n < 200; ++n) assert(!quiet.step(true, 2, .0002f));
    for (float dt : {.0001f, .0002f, .0005f, .001f}) {
        CurrentLimiter limit; limit.reset(max_motor_current);
        assert(limit.step(max_motor_current, {}, 0, max_motor_current, dt) == max_motor_current);
        assert(limit.step(0, {}, 0, max_motor_current, dt) == 0);
        assert(limit.step(max_motor_current, {}, 0, max_motor_current, dt) == max_motor_current);
        assert(limit.step(-max_motor_current, {}, 0, max_motor_current, dt) == -max_motor_current);
    }
}

int main() {
    snap_tracks_position();
    dead_zone_and_damping();
    exact_multi_detent_boundaries();
    detents_dissipate_work();
    bounded_detents_and_tuning();
    assist_limits_and_current_range();
    quantized_slow_motion_pipeline();
    high_strength_preserves_geometry_and_current_limit();
    fast_winding_detents();
    fast_reversal_in_one_detent();
    guarded_detent_response();
    muted_endstop_release();
    terminal_detent_stiffness();
    capture_cannot_hold_a_reversed_or_zero_request();
    sustained_load_reversal();
    spring_reversal_at_center();
    quiet_output_and_immediate_targets();
    std::cout << "PASS: center-based detent snap, strict multi-step thresholds, hysteresis, continuous ramps, damping, passive detents, endstops and immediate current targets.\n";
}
