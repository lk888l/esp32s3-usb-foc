#include "current_observer.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>

using namespace knob;

namespace {
constexpr CarrierCompare zero{2000, 2000, 2000};
constexpr float bus = 11.6f;

CurrentFrame still(uint32_t n) {
    return {25 + 200 * n, 4 * n, 50, {0, 1}, {0, 0}, bus, 0, {1, 0}, zero, zero, zero};
}

void continuity() {
    CurrentObserver obs;
    assert(obs.step(still(0)).result == ObserverResult::seed);
    assert(obs.step(still(1)).valid());
    assert(obs.step(still(1)).result == ObserverResult::gap);
    assert(obs.step(still(3)).result == ObserverResult::gap);
    assert(obs.step(still(4)).valid());
    auto f = still(5);
    f.latch++;
    assert(obs.step(f).result == ObserverResult::gap);
    assert(obs.step(still(6)).result == ObserverResult::gap);
    f = still(7);
    f.midpoint_us += 20;
    assert(obs.step(f).result == ObserverResult::gap);
    obs.reset();
    f = still(0);
    f.midpoint_us = UINT32_MAX - 101;
    f.latch = UINT32_MAX - 1;
    assert(!obs.step(f).valid());
    f.midpoint_us += 200;
    f.latch += 4;
    assert(obs.step(f).valid());
    obs.reset();
    for (unsigned i = 0; i < 1000; ++i) {
        f = still(i);
        f.skew_us = 48 + i % 5;
        assert(obs.step(f).valid() == (i > 0));
    }
    // A gross disagreement cannot authorize an estimated replacement.
    f = still(1000);
    f.amps[1] = .75f;
    assert(obs.step(f).result == ObserverResult::mismatch);
    assert(obs.step(still(1001)).result == ObserverResult::seed);
    assert(obs.step(still(1002)).valid());
}

void isolated_measurement() {
    // A pair captured during a zero request on the 22008. Confirm that the
    // rejected scalar cannot affect either the state or its covariance.
    for (int bad = 0; bad <= 1; ++bad) {
        CurrentObserver obs, opposite;
        for (unsigned n = 0; n < 20; ++n) {
            obs.step(still(n));
            opposite.step(still(n));
        }
        auto f = still(20);
        f.phase[0] = 1;
        f.phase[1] = 2;
        f.amps[bad] = -.26716f;
        f.amps[1-bad] = -.00864f;
        auto u = obs.step(f);
        f.amps[bad] *= -1;
        auto v = opposite.step(f);
        assert(u.valid() && u.result == ObserverResult::single_phase);
        assert(v.result == u.result && u.alpha == v.alpha && u.beta == v.beta);
        assert(std::abs(u.residual[bad]) > .26f && std::abs(u.residual[1-bad]) < .01f);
        assert(std::hypot(u.dq.d, u.dq.q) < .002f);
        auto good = still(21);
        good.amps[0] = .015f;
        const auto back = obs.step(good);
        assert(back.result == ObserverResult::tracked && std::isfinite(back.dq.d));
        f.midpoint_us += 200;
        f.latch += 4;
        assert(opposite.step(f).result == ObserverResult::mismatch);
        assert(opposite.step(still(22)).result == ObserverResult::seed);
        assert(opposite.step(still(23)).result == ObserverResult::tracked);
    }
    auto reject = [](auto modify) {
        CurrentObserver obs;
        for (unsigned n = 0; n < 20; ++n) obs.step(still(n));
        auto f = still(20);
        f.amps[0] = .25f;
        modify(f);
        auto v = obs.step(f);
        assert(!v.valid() && v.result == ObserverResult::mismatch);
    };
    reject([](auto& f) { f.amps[1] = -.25f; }); // both phases
    reject([](auto& f) { f.amps[1] =  .08f; }); // second residual too large
    reject([](auto& f) { f.amps[0] =  .36f; });
    reject([](auto& f) { f.amps[0] =  .32f; f.amps[1] = .06f; }); // reconstructed phase
    reject([](auto& f) { f.omega_e = -15; });
    reject([](auto& f) { f.pair.a = 1870; }); // >0.6 V across the winding
    CurrentObserver init;
    init.step(still(0));
    auto f = still(1);
    f.amps[0] = .27f;
    assert(init.step(f).result == ObserverResult::mismatch);
}

static LowDriveFeedback::Result fresh_feedback(const CurrentEstimate& est, float kp, Dq target, Dq raw, float limit) {
    return LowDriveFeedback{}.step(est, kp, target, raw, limit, 0);
}

void raw_fallback_transient() {
    // Replay the C/A phase pair and carrier compares around the largest
    // observed zero-torque spike. The rejection still reaches the raw path.
    CurrentObserver stationary;
    for (unsigned n = 0; n < 20; ++n) stationary.step(still(n));
    auto glitch = still(20);
    glitch.bus = 11.484f;
    glitch.phase[0] = 2;
    glitch.phase[1] = 0;
    glitch.amps[0] = -.7568f;
    glitch.amps[1] = .0026f;
    glitch.rotor = park_frame(1.997f);
    glitch.before = glitch.pair = {2000,1983,1981};
    glitch.tail = {2000,1982,1980};
    const auto rejected = stationary.step(glitch);
    const auto measured = park({.0026f,.7542f,-.7568f}, glitch.rotor);
    assert(!rejected.valid() && rejected.result == ObserverResult::mismatch);
    assert(fresh_feedback(rejected, 3, {}, measured, .8f).zero);
    assert(stationary.step(still(21)).result == ObserverResult::seed);
    assert(stationary.step(still(22)).valid());

    for (float sign : {-1.f, 1.f}) {
        CurrentObserver obs;
        for (unsigned i = 0; i < 40; ++i) obs.step(still(i));
        // Consecutive discrepant pairs remain a hard mismatch, even
        // though their low-voltage history permits a smaller raw P gain.
        auto f = still(40);
        f.amps[1] = sign * .21f;
        assert(obs.step(f).result == ObserverResult::single_phase);
        f = still(41);
        f.amps[0] = sign * .22f;
        const auto u = obs.step(f);
        assert(!u.valid() && u.result == ObserverResult::mismatch && u.quiet_mismatch);
        const Dq raw{sign * .2f, -sign * .146f};
        const auto correction = fresh_feedback(u, 3, {}, raw, .7f);
        assert(!correction.zero && std::abs(correction.gain * std::hypot(raw.d, raw.q) - .02f) < 1e-6f);
        assert(fresh_feedback(u, .03f, {}, raw, .7f).gain == .03f);
        assert(fresh_feedback(u, 3, {.12f, 0}, raw, .7f).gain == 3);
        assert(fresh_feedback(u, 3, {.042f, 0}, raw, .7f).gain < 3);
        assert(fresh_feedback(u, 3, {}, raw, .30f).zero);
        assert(fresh_feedback(u, 3, {}, raw, 0).zero);
        assert(fresh_feedback(u, 3, {}, {0, .6f}, .8f).zero);
        assert(fresh_feedback(u, 3, {}, {0, 0}, .8f).gain == 3);
        // Large spike captured during a stationary zero-current test.
        const Dq spike{sign * .793f, -sign * .363f};
        assert(fresh_feedback(u, 3, {}, spike, .8f).zero);
        assert(!fresh_feedback(u, 3, {0,.12f}, spike, .8f).zero);
        auto seed = obs.step(still(42));
        assert(seed.result == ObserverResult::seed && fresh_feedback(seed, 3, {}, raw, .7f).gain == 3);
        assert(obs.step(still(43)).valid());
        for (int k = 0; k < 2; ++k) {
            auto high = still(44+3*k);
            high.amps[1] = sign * .24f;
            if (k == 0) high.before.c = 1580;
            else high.omega_e = sign * 15;
            const auto v = obs.step(high);
            assert(!v.valid() && v.result == ObserverResult::mismatch && !v.quiet_mismatch);
            assert(fresh_feedback(v, 3, {}, raw, .7f).gain == 3);
            obs.step(still(45+3*k));
            obs.step(still(46+3*k));
        }
    }
}

void moving_pair_recovery() {
    CurrentFeedback feedback;
    CurrentEstimate miss, good, seed;
    miss.result = ObserverResult::mismatch;
    good.result = ObserverResult::tracked;
    good.dq = {.01f, .19f};
    seed.result = ObserverResult::seed;
    const auto check = [](auto fb, float limit, Dq target, Dq input) {
        assert(!fb.zero);
        assert(std::abs(fb.gain * std::hypot(target.d - input.d, target.q - input.q) - limit) < 1e-6f);
    };
    // Fixed-axis trace. The first pair of an upward step read -567 mA
    // just after a 43 mA sample. Keep the winding term even on rejection.
    const Dq target{.16f, 0}, raw{-.567f, -.001f};
    assert(feedback.step(seed, 3, target, raw, .8f, 0, true).gain == 3);
    const auto fb = feedback.step(miss, 3, target, raw, .8f, 0, true);
    check(fb, .05f, target, raw);
    WindingFeedforward winding;
    const auto ff = winding.step(target, fb.gain, false);
    const float v = ff.d + fb.gain * (target.d - raw.d);
    assert(v > 1.3f && v < 1.39f);
    check(feedback.step(seed, 3, target, raw, .8f, 0, true), .05f, target, raw);
    check(feedback.step(good, 3, target, raw, .8f, 0, true), .05f, target, good.dq);
    assert(feedback.step(good, 3, target, raw, .8f, 0, true).gain == 3);

    for (float sign : {-1.f, 1.f}) {
        const Dq turn{0, sign * .014f}, bad{.296f, sign * .426f};
        const float w = sign * 118.f;
        check(feedback.step(miss, 3, turn, bad, .7f, w), .05f, turn, bad);
        assert(feedback.step(seed, 3, turn, turn, .7f, w).gain == 3);
        check(feedback.step(miss, 3, turn, bad, .7f, w), .05f, turn, bad);
        check(feedback.step(seed, 3, turn, bad, .7f, w), .05f, turn, bad);
        good.result = ObserverResult::single_phase;
        check(feedback.step(good, 3, turn, bad, .7f, w), .05f, turn, good.dq);
        assert(feedback.step(good, 3, turn, bad, .7f, w).gain == 3);
        // Respect a lower P gain, including zero. Foldback is independent.
        assert(feedback.step(miss, .01f, turn, bad, 0, w).gain == .01f);
        assert(feedback.step(miss, 0, turn, bad, 0, w).gain == 0);
        feedback.reset();
        assert(feedback.step(good, 3, turn, bad, .7f, w).gain == 3);
        for (auto reason : {ObserverResult::gap, ObserverResult::invalid, ObserverResult::off}) {
            CurrentEstimate broken;
            broken.result = reason;
            check(feedback.step(miss, 3, turn, bad, .7f, w), .05f, turn, bad);
            assert(feedback.step(broken, 3, turn, bad, .7f, w).gain == 3);
            assert(feedback.step(seed, 3, turn, bad, .7f, w).gain == 3);
        }
    }
    // Quiet holds keep the stricter bound and an all-low request has priority.
    miss.quiet_mismatch = true;
    check(feedback.step(miss, 3, {}, raw, .8f, 0), .02f, {}, raw);
    assert(feedback.step(seed, 3, {}, raw, .6f, 0).zero);
    feedback.reset();
    assert(feedback.step(miss, 3, {}, raw, 0, 0).zero);
}

void recovery_after_rejection() {
    LowDriveFeedback guard;
    CurrentEstimate mismatch, estimate, seed;
    mismatch.result = ObserverResult::mismatch;
    estimate.result = ObserverResult::tracked;
    estimate.dq = {.03f, -.04f};
    seed.result = ObserverResult::seed;
    constexpr Dq raw{.16f, -.12f};
    auto step = [&](const CurrentEstimate& s, float target = 0, float speed = 0) {
        return guard.step(s, 3, {0, target}, raw, .8f, speed);
    };
    // No history, no low-voltage evidence: hand the first rejection to PI.
    assert(step(mismatch).gain == 3);
    for (int n = 1; n < 9; ++n) assert(step(estimate).gain == 3);
    assert(std::abs(step(mismatch).gain - .1f) < 1e-6f);
    assert(std::abs(step(seed).gain - .1f) < 1e-6f);
    // The 20 mV bound follows the actual P input, not the raw magnitude.
    for (int n = 2; n < 20; ++n)
        assert(std::abs(step(estimate).gain - .4f) < 1e-6f);
    assert(step(estimate).gain == 3);

    mismatch.quiet_mismatch = true;
    for (float sign : {-1.f, 1.f}) {
        guard.reset();
        assert(step(mismatch).gain < 3);
        assert(step(estimate, sign * .12f).gain == 3);
        assert(step(seed).gain == 3);
        assert(step(mismatch).gain < 3);
        assert(step(estimate, 0, sign * 18.f).gain < 3);
        assert(step(estimate, 0, sign * 70.f).gain == 3);
        assert(step(seed).gain == 3);
    }
    for (auto reason : {ObserverResult::invalid, ObserverResult::gap, ObserverResult::off}) {
        assert(step(mismatch).gain < 3);
        CurrentEstimate broken;
        broken.result = reason;
        assert(step(broken).gain == 3);
        assert(step(estimate).gain == 3);
    }
    // ADC pairs measured during a burst with all three phases low. A
    // rejected pair close to the current budget always requests zero.
    assert(step(mismatch).gain < 3);
    mismatch.quiet_mismatch = false;
    const Dq large = park({.38f, .446f, -.826f}, park_frame(1.2f));
    assert(guard.step(mismatch, 3, {}, large, .8f, 0).zero);
    assert(guard.step(mismatch, 3, {}, raw, 0, 0).zero);
    guard.reset();
    assert(step(seed).gain == 3);
    // Captured after a brief speed excursion during a 10 mA hold.
    // The untrusted seed produced a 2.54 V q correction without this guard.
    for (auto reason : {ObserverResult::seed, ObserverResult::gap, ObserverResult::mismatch}) {
        guard.reset();
        CurrentEstimate raw_pair;
        raw_pair.result = reason;
        const auto result = guard.step(raw_pair, 3, {0, .00985f}, {.06656f, .88572f}, .8f, 17.94f);
        assert(result.zero);
        assert(step(seed, .01f, 25.f).gain < 3);
        assert(step(estimate, .12f, 25.f).gain == 3);
    }
}

void weak_reseed() {
    // The two real ADC samples moved together (~43 mA switch hold).
    // Do not alternate between unbounded seed feedback and rejection.
    for (int reset_kind = 0; reset_kind < 9; ++reset_kind) {
        CurrentObserver obs;
        for (unsigned i = 0; i < 32; ++i) obs.step(still(i));
        for (unsigned i = 32; i < 80; ++i) {
            auto f = still(i);
            f.before = f.pair = f.tail = {1881, 2000, 1978};
            f.amps[0] = f.amps[1] = (i & 1) ? .18f : -.27f;
            const auto r = obs.step(f);
            assert(!r.valid() && r.result == ObserverResult::mismatch && r.quiet_mismatch);
            const auto measured = park({f.amps[0], f.amps[1], -f.amps[0] - f.amps[1]}, f.rotor);
            const auto fb = fresh_feedback(r, 3, {0,-.043f}, measured, .8f);
            assert(!fb.zero && fb.gain * std::hypot(measured.d, measured.q + .043f) <= .02001f);
        }
        auto next = still(80);
        next.amps[0] = .25f;
        switch (reset_kind) {
            case 0: next.amps[0] = .01f; break;
            case 1: next.latch += 4; break;
            case 2: next.midpoint_us += 11; break;
            case 3: next.omega_e = -15; break;
            case 4: next.before.b = 1580; break;
            case 5: next.pair.c = 1560; break;
            case 6: obs.reset(); break;
            case 7: obs.set_noise({.015f,.015f,.02f}); break;
            case 8: next.amps[0] = 0; next.amps[1] = .12f; break;
        }
        auto r = obs.step(next);
        assert(r.result == ObserverResult::seed && !r.quiet_mismatch);
        assert(fresh_feedback(r, 3, {}, {0, .25f}, .8f).gain == 3);
        if (reset_kind == 0) assert(obs.step(still(81)).valid());
    }
}

void reseed_voltage_envelope() {
    for (float sign : {-1.f, 1.f}) {
        for (uint16_t compare : {2000, 1690}) {
            CurrentObserver obs;
            for (unsigned i = 0; i < 24; ++i) obs.step(still(i));
            auto f = still(24);
            f.amps[0] = f.amps[1] = sign * .28f;
            auto bad = obs.step(f);
            assert(bad.result == ObserverResult::mismatch && bad.quiet_mismatch);
            auto seed = still(25);
            seed.before.a = compare;
            seed.amps[0] = sign * .16f; // 185 mA vector at the second reading
            auto r = obs.step(seed);
            assert(!r.valid());
            // At zero voltage this is another questionable pair. With a
            // recent 1.8 V line span the same data is a plausible seed.
            if (compare == 2000) {
                assert(r.result == ObserverResult::mismatch && r.quiet_mismatch);
                assert(obs.step(still(26)).result == ObserverResult::seed);
                assert(obs.step(still(27)).valid());
            } else {
                assert(r.result == ObserverResult::seed && !r.quiet_mismatch);
            }
        }
    }
}

void invalid_input() {
    CurrentObserver obs;
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    constexpr float inf = std::numeric_limits<float>::infinity();
    auto invalid = [&](auto corrupt) {
        auto f = still(2);
        corrupt(f);
        obs.reset();
        assert(!obs.step(still(0)).valid());
        assert(obs.step(still(1)).valid());
        assert(obs.step(f).result == ObserverResult::invalid);
        assert(!obs.step(still(3)).valid());
    };
    invalid([](auto& f) { f.phase[0] = 3; });
    invalid([](auto& f) { f.phase[1] = f.phase[0]; });
    invalid([](auto& f) { f.amps[0] = nan; });
    invalid([](auto& f) { f.amps[1] = -inf; });
    invalid([](auto& f) { f.amps[1] = absolute_current_trip; });
    invalid([](auto& f) { f.skew_us = 44; });
    invalid([](auto& f) { f.skew_us = 56; });
    invalid([](auto& f) { f.bus = 0; });
    invalid([](auto& f) { f.bus = nan; });
    invalid([](auto& f) { f.omega_e = inf; });
    invalid([](auto& f) { f.rotor.s = nan; });
    invalid([](auto& f) { f.rotor.c = 0; });
    invalid([](auto& f) { f.before.a = 699; });
    invalid([](auto& f) { f.pair.c = 2001; });
    invalid([](auto& f) { f.tail = {1900, 1800, 1500}; });
}

void zero_noise_and_weighting() {
    CurrentObserver quiet, noisy;
    quiet.set_noise({.015f,.02f,.025f});
    noisy.set_noise({.10f,.02f,.025f});
    for (unsigned i = 0; i < 400; ++i) {
        auto f = still(i);
        f.phase[0] = i % 3;
        f.phase[1] = (f.phase[0] + 1 + i % 2) % 3;
        auto y = quiet.step(f);
        noisy.step(f);
        assert(y.dq.d == 0 && y.dq.q == 0);
        assert(!i || y.resistance == CurrentObserver::nominal_resistance);
    }
    auto f = still(400);
    f.amps[0] = .040f;
    auto lo = quiet.step(f);
    auto hi = noisy.step(f);
    assert(lo.valid() && hi.valid() && lo.dq.d > 0 && hi.dq.d > 0);
    assert(lo.dq.d > 5 * hi.dq.d);
    assert(hi.resistance == CurrentObserver::nominal_resistance);
}

void low_excitation_gain() {
    CurrentObserver idle;
    idle.set_noise({.017f, .018f, .025f});
    uint32_t state = 9876;
    float sum = 0;
    for (unsigned i = 0; i < 4128; ++i) {
        auto f = still(i);
        for (int j = 0; j < 2; ++j) {
            f.phase[j] = (i + j) % 3;
            state = 1664525U * state + 1013904223U;
            const float noise = ((state >> 8) * (1.f / 16777216) - .5f) * 3.4641016f;
            f.amps[j] = noise * (f.phase[j] == 2 ? .025f : .018f);
        }
        const auto u = idle.step(f);
        if (i < 32) continue;
        assert(u.result == ObserverResult::tracked);
        sum += u.dq.d * u.dq.d + u.dq.q * u.dq.q;
    }
    assert(std::sqrt(sum / 4096) < .0022f);

    // Measure the effect of a 20 mA residual with the same prior and
    // command. Both carrier slots and the back EMF must restore full
    // correction promptly, even on the first frame after a long rest.
    const auto gain = [](unsigned before, unsigned pair, float speed) {
        CurrentObserver a;
        for (unsigned i = 0; i < 100; ++i) a.step(still(i));
        CurrentObserver b = a;
        auto f = still(100);
        f.omega_e = speed;
        f.before.a -= before;
        f.pair.a -= pair;
        const auto x = a.step(f);
        f.amps[0] = .02f;
        const auto y = b.step(f);
        assert(x.valid() && y.valid() && !x.downweighted && !y.downweighted);
        return (y.dq.d - x.dq.d) / .02f;
    };
    const float rest = gain(0, 0, 0);
    const float mid = gain(50, 0, 0);
    const float full = gain(120, 0, 0);
    assert(rest > 0 && rest < mid && mid < full);
    assert(std::abs(full - gain(0, 120, 0)) < 1.e-5f);
    assert(std::abs(full - gain(160, 160, 0)) < 1.e-5f);
    for (float sign : {-1.f, 1.f}) {
        const float slow = gain(0, 0, sign * 7.5f);
        assert(rest < slow && slow < full);
        assert(std::abs(full - gain(0, 0, sign * 15)) < .0002f);
    }
}

void robust_innovations() {
    // Bursts seen with the bridge held at zero: simultaneous excursions
    // in both real phases below the existing 180 mA hard gate.
    for (float sign : {-1.f, 1.f}) {
        CurrentObserver obs;
        for (unsigned n = 0; n < 100; ++n) obs.step(still(n));
        for (unsigned n = 100; n < 132; ++n) {
            auto f = still(n);
            f.phase[0] = n % 3;
            f.phase[1] = (n + 1) % 3;
            f.amps[0] = sign * .140f;
            f.amps[1] = sign * .150f;
            const auto u = obs.step(f);
            assert(u.result == ObserverResult::tracked && u.downweighted);
            assert(std::abs(u.residual[0]) > .12f && std::abs(u.residual[1]) > .12f);
            assert(std::hypot(u.alpha, u.beta) < .012f);
            assert(u.common_a == 0 && u.disturbance_v[0] == 0 && u.disturbance_v[1] == 0);
        }
        auto ok = obs.step(still(132));
        assert(ok.valid() && !ok.downweighted);
        auto f = still(133);
        f.amps[0] = f.amps[1] = sign * .23f;
        assert(obs.step(f).result == ObserverResult::mismatch);
        assert(obs.step(still(134)).result == ObserverResult::seed);
    }
}

void residual_observers() {
    for (const float bias : {-.015f, .015f, .04f}) {
        CurrentObserver obs, fixed_pair;
        CurrentEstimate result;
        for (unsigned i = 0; i < 300; ++i) {
            auto f = still(i);
            f.amps[0] = f.amps[1] = bias;
            // A constant pair cannot distinguish common drift from
            // current on the missing phase, even at zero applied voltage.
            assert(fixed_pair.step(f).common_a == 0);
            f.phase[0] = i % 3; f.phase[1] = (i + 1) % 3;
            result = obs.step(f);
            assert(std::abs(result.common_a) <= .025f);
            for (auto v : result.disturbance_v) assert(std::abs(v) <= .20f);
            if (i < 4) assert(result.common_a == 0);
            if (i > 0) assert(result.valid());
        }
        assert(std::abs(result.common_a - std::clamp(bias, -.025f, .025f)) < .0001f);
        auto spike = still(300);
        spike.amps[0] = -.26f;
        spike.amps[1] = bias;
        const auto isolated = obs.step(spike);
        assert(isolated.result == ObserverResult::single_phase);
        assert(isolated.common_a == result.common_a);
        assert(isolated.disturbance_v[0] == 0 && isolated.disturbance_v[1] == 0);
        assert(obs.step(still(302)).result == ObserverResult::gap);
        const auto after = obs.step(still(303));
        assert(after.valid() && after.common_a == 0);
        assert(after.disturbance_v[0] == 0 && after.disturbance_v[1] == 0);
    }
    // Consistent stationary differential residuals signify model error.
    // The unmeasured phase is never used to identify a shared offset.
    CurrentObserver obs;
    CurrentEstimate result;
    for (unsigned i = 0; i < 300; ++i) {
        auto f = still(i);
        f.phase[0] = i % 3; f.phase[1] = (i + 1) % 3;
        for (int j = 0; j < 2; ++j) f.amps[j] = f.phase[j] == 0 ? .02f : -.01f;
        result = obs.step(f);
    }
    assert(std::abs(result.common_a) < .001f && result.disturbance_v[0] > .03f);
    assert(std::abs(result.disturbance_v[1]) < .01f);
}

void bounded_setpoint_transients() {
    std::mt19937 rng(0x22008u);
    std::uniform_real_distribution<float> command(-.8f, .8f);
    for (const float kp : {0.f, .5f, 3.f, 20.f}) {
        WindingFeedforward shaped, base;
        for (int n = 0; n < 6000; ++n) {
            if (n % 157 == 0) { shaped.reset(); base.reset(); }
            const Dq target{command(rng), command(rng)};
            const bool good = n % 23 != 0;
            const auto a = shaped.step(target, kp, good);
            const auto b = base.step(target, kp, false);
            const float bound = good ? std::min(kp, 3.f) * .15f : 0.f;
            assert(std::abs(a.d - b.d) <= bound + 2e-6f);
            assert(std::abs(a.q - b.q) <= bound + 2e-6f);
            if (!good) {
                // A fallback following recent large changes clears both
                // delayed transient taps, even if the next frame recovers.
                const auto after = shaped.step(target, kp, true);
                const auto plain = base.step(target, kp, false);
                assert(after.d == plain.d && after.q == plain.q);
            }
        }
    }
}

void transient_torque_for_damping() {
    for (float sign : {-1.f, 1.f}) {
        WindingFeedforward ff;
        assert(ff.reversal_damping() == 0);
        ff.step({sign * .5f, 0}, 3);
        assert(ff.reversal_damping() == 0);
        for (int i = 0; i < 500; ++i) {
            ff.step({0, sign * .4f}, 3);
            const float q = sign * ff.reversal_damping();
            assert(q >= 0 && q <= .05f);
            if (!i) assert(q == .05f);
        }
        assert(std::abs(ff.reversal_damping()) < 1e-5f);
        ff.step({0, 0}, 3);
        assert(sign * ff.reversal_damping() < 0);
        ff.step({0, sign * .3f}, 3, false);
        assert(ff.reversal_damping() == 0);
        ff.step({0, sign * .3f}, 3);
        assert(ff.reversal_damping() == 0);
        ff.step({0, -sign * .4f}, 3);
        ff.reset();
        assert(ff.reversal_damping() == 0);
    }
}

void winding_feedforward() {
    for (float limit : {.08f, .35f, .8f, 2.f}) {
        for (float voltage : {0.f, 1.5f, 4.32f, 8.f}) {
            const auto r = WindingFeedforward::response(20, pi / 18, limit, voltage, 0, 0, 0, 0);
            assert(r.spring_limit >= 0 && r.spring_limit <= r.current_limit && r.current_limit <= limit);
            assert(r.spring_limit * WindingFeedforward::ohms <= .90001f * voltage);
        }
    }
    for (float sign : {-1.f, 1.f}) {
        WindingFeedforward filter;
        constexpr float dt = .0002f;
        float last = 0;
        for (int i = 0; i < 1500; ++i) last = sign * filter.back_emf(sign * 200, dt);
        assert(last > .599f && last <= .6f);
        assert(filter.emf_release() == 0);
        CurrentLoop loop;
        auto voltage = loop.step({sign * .15f, sign * .15f}, .001f, 0, 1000, 4);
        const Dq hold = voltage;
        loop.unwind_emf(-sign * .3f);
        voltage = loop.step({}, .0002f, 0, 60, 4);
        assert(voltage.d == hold.d && voltage.q == hold.q);
        const float slightly_slower = sign * filter.back_emf(sign * 140, dt);
        const float expected = last + dt * 25 * (.6f * CurrentObserver::flux * 140 - last);
        assert(std::abs(slightly_slower - expected) < 1e-6f);
        assert(filter.emf_release() == 0);
        for (int i = 0; i < 60; ++i) {
            const float next = sign * filter.back_emf(0, dt);
            assert(next >= 0 && next <= last);
            const float release = filter.emf_release();
            assert(release * sign >= 0 && release * sign <= .025f);
            const float previous_q = sign * voltage.q;
            loop.unwind_emf(release);
            voltage = loop.step({}, .0002f, 0, 60, 4);
            assert(voltage.d == hold.d && voltage.q * sign >= 0);
            assert(voltage.q * sign <= previous_q && previous_q - voltage.q * sign <= .025001f);
            last = next;
        }
        assert(last < .12f && voltage.q == 0);
        for (int i = 0; i < 250; ++i) {
            const float next = sign * filter.back_emf(-sign * 300, dt);
            assert(next >= -.6f && next <= last);
            if (last <= 0) assert(last - next <= .00301f);
            last = next;
        }
    }
    WindingFeedforward winding;
    const Dq target{.08f, -.16f};
    for (int i = 0; i < 5; ++i) {
        const Dq voltage = winding.step(target, 3);
        const float gain = WindingFeedforward::ohms - (i < 2 ? 2.55f : i == 2 ? .75f : 0);
        const float d_lead = i == 0 ? .300f : i == 1 ? -.0864f : i == 2 ? .0384f : 0;
        const float q_lead = i == 0 ? -.450f : i == 1 ? .1296f : i == 2 ? -.0576f : 0;
        assert(std::abs(voltage.d - gain * target.d - d_lead) < 1e-6f);
        assert(std::abs(voltage.q - gain * target.q - q_lead) < 1e-6f);
    }
    winding.reset();
    // At re-seed, preserve R feedforward and the delay weighting but do
    // not inject the transient lead or a delayed negative taper.
    const auto fallback = winding.step(target, 3, false);
    const auto recovered = winding.step(target, 3, true);
    assert(std::abs(fallback.d - (WindingFeedforward::ohms - 2.55f) * target.d) < 1e-6f);
    assert(std::abs(recovered.q - fallback.q) < 1e-6f);
    winding.reset();
    const auto zero_voltage = winding.step({}, 3);
    assert(zero_voltage.d == 0 && zero_voltage.q == 0);
    assert(winding.back_emf(200, .0002f) < .004f);
    for (int i = 0; i < 5000; ++i) assert(winding.back_emf(200, .0002f) <= .6f);
    assert(winding.back_emf(200, .0002f) > .599f);
    for (int i = 0; i < 5000; ++i) assert(winding.back_emf(-100, .0002f) >= -.385f);
    assert(winding.back_emf(-100, .0002f) < -.383f);
    winding.reset();
    assert(winding.back_emf(0, .0002f) == 0);
    assert(winding.back_emf(100, .0002f) > 0);
    assert(winding.back_emf(std::numeric_limits<float>::infinity(), .0002f) == 0);
    assert(winding.back_emf(100, 0) == 0);
    const auto pure = winding.step(target, 0);
    assert(pure.d == target.d * WindingFeedforward::ohms && pure.q == target.q * WindingFeedforward::ohms);
    CurrentLoop loop;
    for (int i = 0; i < 500; ++i) {
        Dq demand{0, (i % 17) < 6 ? .8f : -.8f};
        auto voltage = loop.step(demand, .0002f, 3, 60, 4.3f, winding.step(demand, 3));
        assert(std::hypot(voltage.d, voltage.q) <= 4.30001f);
    }
}

// Independent continuous RL plant sampled analytically at the individual
// phase times. The simulated command changes both on a TEZ at the first
// measurement and in the unmeasured interval between ADC bursts.
struct Plant {
    double a = 0, b = 0;
    double r = 9.45, l = .0013;
    double theta = 0, omega = 0;
    void advance(CarrierCompare c, double dt = .000050) {
        const double va = (double(c.b) + c.c - 2 * c.a) * bus / 6000;
        const double vb = (double(c.c) - c.b) * bus / (2000 * std::sqrt(3.));
        const double decay = std::exp(-dt * r / l);
        const double e = CurrentObserver::flux * omega;
        // Integrate a rotating EMF in 10 subintervals per carrier. The
        // independent plant does not share the EKF's angle approximation.
        const double sub = std::exp(-dt * .1 * r / l);
        if (omega != 0) {
            for (int n = 0; n < 10; ++n) {
                const double t = theta + (.5 + n) * omega * dt * .1;
                a = a * sub + (va + e * std::sin(t)) * (1 - sub) / r;
                b = b * sub + (vb - e * std::cos(t)) * (1 - sub) / r;
            }
        } else {
            a = a * decay + va * (1 - decay) / r;
            b = b * decay + vb * (1 - decay) / r;
        }
        theta = std::remainder(theta + omega * dt, double(tau));
    }
    double phase(int p) const {
        return a * std::cos(p * tau / 3) + b * std::sin(p * tau / 3);
    }
    Dq dq() const {
        return {float(a * std::cos(theta) + b * std::sin(theta)),
                float(b * std::cos(theta) - a * std::sin(theta))};
    }
};
void dynamic_test(double speed, bool flywheel = false, unsigned skew_us = 50) {
    CurrentObserver obs;
    Plant plant;
    plant.omega = speed;
    std::mt19937 gen(8053);
    std::normal_distribution<float> noise(0,1);
    std::array<float, 3> sigma{.015f,.019f,.026f};
    obs.set_noise(sigma);
    auto pair = zero, tail = zero;
    double raw = 0, estimated = 0;
    unsigned count = 0;
    float last_r = 0;
    for (unsigned n = 0; n < 12000; ++n) {
        auto f = still(n);
        f.omega_e = float(speed);
        // Keep the first reading on the same 200 us grid. Vary the
        // second reading across the entire allowed ADC skew range.
        f.skew_us = skew_us;
        f.midpoint_us = 200 * n + skew_us / 2;
        f.before = (n % 19 < 10) ? CarrierCompare{2000,1780,1610} : CarrierCompare{1570,2000,1810};
        f.pair = n % 6 < 3 ? CarrierCompare{1450,1950,2000} : CarrierCompare{2000,1750,1430};
        f.tail = n % 11 < 5 ? f.pair : f.before;
        plant.advance(pair, (100 - skew_us) * 1e-6);
        plant.advance(tail);
        plant.advance(f.before);
        f.rotor = park_frame(float(plant.theta + (skew_us / 2) * 1e-6 * speed));
        f.phase[0] = n % 3;
        f.phase[1] = (n + 1) % 3;
        for (int s = 0; s < 2; ++s) {
            if (s == 1) plant.advance(f.pair, skew_us * 1e-6);
            f.amps[s] = float(plant.phase(f.phase[s])) + noise(gen) * sigma[f.phase[s]];
        }
        pair = f.pair; tail = f.tail;
        auto y = obs.step(f, flywheel);
        if (n == 0) continue;
        assert(y.valid());
        assert(y.resistance >= CurrentObserver::min_resistance && y.resistance <= CurrentObserver::max_resistance);
        if (n < 80) continue;
        std::array<float, 3> i{};
        i[f.phase[0]] = f.amps[0]; i[f.phase[1]] = f.amps[1];
        i[3-f.phase[0]-f.phase[1]] = -f.amps[0]-f.amps[1];
        const Dq m = park(i, f.rotor);
        const Dq truth = plant.dq();
        const auto phases = y.currents();
        const auto projected = park(phases, float(plant.theta));
        assert(std::abs(phases[0] + phases[1] + phases[2]) < 1e-6f);
        assert(std::abs(projected.d - y.dq.d) < 1e-5f);
        assert(std::abs(projected.q - y.dq.q) < 1e-5f);
        auto error = [truth](Dq x) {
            return std::pow(x.d - truth.d, 2) + std::pow(x.q - truth.q, 2);
        };
        raw += error(m);
        estimated += error(y.dq);
        last_r = y.resistance;
        ++count;
    }
    std::printf("speed %.0f rad/s electrical, skew %u us: raw %.2f mA, EKF %.2f mA RMS, R %.3f ohm\n",
        speed, skew_us, 1000*std::sqrt(raw/count), 1000*std::sqrt(estimated/count), last_r);
    assert(estimated < .2 * raw);
    if (speed == 0) assert(std::abs(last_r - plant.r) < .35);
    else assert(last_r == CurrentObserver::nominal_resistance);
}

// Match the board's 2.6 ms high/low test. The legacy command can latch
// at the first TEZ. The scheduled command latches at the flush TEZ after
// both readings. Evaluate the independent plant, never the EKF output.
double closed_loop(bool use_observer, bool use_feedforward, bool scheduled, Plant plant = {}, bool spikes = false) {
    CurrentObserver observer;
    CurrentFeedback recovery;
    CurrentLoop controller;
    WindingFeedforward winding;
    std::mt19937 rng(41);
    std::normal_distribution<float> noise(0, 1);
    const std::array<float, 3> sigma{.015f, .019f, .026f};
    observer.set_noise(sigma);
    auto pair = zero, tail = zero, pending = zero;
    double total[2]{};
    int count[2]{};
    for (unsigned n = 0; n < 6000; ++n) {
        auto f = still(n);
        plant.advance(pair);
        plant.advance(tail);
        plant.advance(tail);
        f.before = tail;
        f.pair = pair = scheduled ? tail : pending;
        f.tail = tail = pending;
        const int a = n % 3, b = (n + 1) % 3;
        f.phase[0] = a;
        f.phase[1] = b;
        std::array<float, 3> amps{};
        f.amps[0] = amps[a] = float(plant.phase(a)) + sigma[a] * noise(rng);
        plant.advance(pair);
        f.amps[1] = amps[b] = float(plant.phase(b)) + sigma[b] * noise(rng);
        amps[3-a-b] = -amps[a] - amps[b];
        const bool inject = spikes && n % 234 == 39;
        if (inject) {
            // Inject a bad pair on an upward step, without disturbing the
            // independent RL plant. Both phase residuals must be rejected.
            assert(a == 0 && b == 1 && n % 26 == 13);
            f.amps[0] = amps[a] = (n / 234) % 2 ? -.567f : .630f;
            f.amps[1] = amps[b] = -.5f * amps[a];
            amps[2] = -amps[a] - amps[b];
        }
        const auto measured = park(amps, f.rotor);
        const auto estimate = observer.step(f);
        if (inject) assert(estimate.result == ObserverResult::mismatch);
        if (n && !spikes) assert(estimate.valid());
        const unsigned level = (n / 13) % 2;
        const Dq target{level ? .16f : .04f, 0};
        const auto fb = use_feedforward ? recovery.step(estimate, 3, target, measured, .8f, 0, true)
                                        : CurrentFeedback::Result{3};
        assert(!fb.zero);
        Dq ff = use_feedforward ? winding.step(target, fb.gain, estimate.result == ObserverResult::tracked) : Dq{};
        if (use_observer && estimate.valid()) {
            ff.d += fb.gain * (measured.d - estimate.dq.d);
            ff.q += fb.gain * (measured.q - estimate.dq.q);
        }
        const Dq voltage = controller.step({target.d - measured.d, -measured.q}, .0002f, fb.gain, 60, 4.3f, ff);
        if (inject) {
            assert(fb.gain < .12f && voltage.d > .8f && voltage.d < 1.8f);
            assert(std::abs(voltage.q) < .15f);
        }
        assert(std::hypot(voltage.d, voltage.q) <= 4.30001f);
        assert(std::hypot(plant.a, plant.b) < .8);
        const auto duty = svpwm(voltage, 0, bus);
        auto compare = [](float x) { return static_cast<uint16_t>((1-x)*2000+.5f); };
        pending = {compare(duty[0]), compare(duty[1]), compare(duty[2])};
        if (n >= 2000 && n % 13 >= 6) {
            total[level] += plant.a;
            ++count[level];
        }
    }
    return (total[1] / count[1] - total[0] / count[0]) / .12;
}
}

int main() {
    continuity();
    isolated_measurement();
    raw_fallback_transient();
    recovery_after_rejection();
    moving_pair_recovery();
    weak_reseed();
    reseed_voltage_envelope();
    invalid_input();
    zero_noise_and_weighting();
    low_excitation_gain();
    robust_innovations();
    residual_observers();
    bounded_setpoint_transients();
    winding_feedforward();
    transient_torque_for_damping();
    dynamic_test(0);
    dynamic_test(120);
    dynamic_test(-120);
    for (float sign : {-1.f, 1.f}) {
        for (float speed : {420.f, 600.f, 700.f, 770.f, 840.f})
            for (unsigned skew : {45u, 50u, 55u}) dynamic_test(sign * speed, true, skew);
        auto f = still(0);
        CurrentObserver obs;
        f.omega_e = sign * 600.01f;
        assert(obs.step(f).result == ObserverResult::invalid);
        f.omega_e = sign * 840.01f;
        assert(obs.step(f, true).result == ObserverResult::invalid);
        WindingFeedforward winding;
        for (int i = 0; i < 2000; ++i) winding.back_emf(700 * sign, .0002f, true);
        assert(std::abs(winding.back_emf(700 * sign, .0002f, true) - sign * 4.28f) < .001f);
        assert(std::abs(winding.back_emf(0, .0002f, true)) < .6f);
        assert(winding.back_emf(-700 * sign, .0002f, true) * sign < -3);
    }
    for (bool scheduled : {false, true}) {
        const auto baseline = closed_loop(false, false, scheduled);
        const auto filtered = closed_loop(true, false, scheduled);
        const auto compensated = closed_loop(true, true, scheduled);
        std::printf("Simulated 40/160 mA step gain (%s): raw %.3f, EKF %.3f, EKF + FF %.3f\n",
            scheduled ? "after pair" : "first TEZ", baseline, filtered, compensated);
        assert(baseline > .15 && baseline < .35 && std::abs(filtered-baseline) < .05);
        assert(compensated > .8 && compensated < 1.1);
        const auto with_spikes = closed_loop(true, true, scheduled, {}, true);
        assert(std::abs(with_spikes - compensated) < .005);
    }
    // Vary the plant only, leaving the controller model and noise sequence
    // unchanged. Check both ends of the fitted R and L ranges at low load.
    double minimum = 10, maximum = 0;
    for (double r : {7.2, 8.9, 10.8}) {
        for (double l : {.00105, .00120, .00132}) {
            Plant motor;
            motor.r = r;
            motor.l = l;
            const auto raw = closed_loop(false, false, false, motor);
            const auto compensated = closed_loop(true, true, true, motor);
            assert(std::abs(1 - compensated) < std::abs(1 - raw));
            minimum = std::min(minimum, compensated);
            maximum = std::max(maximum, compensated);
        }
    }
    std::printf("Scheduled step gain over nine RL plants: %.3f to %.3f\n", minimum, maximum);
}
