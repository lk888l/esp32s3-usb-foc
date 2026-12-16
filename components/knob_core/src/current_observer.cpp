#include "current_observer.hpp"
#include <algorithm>
#include <cmath>

namespace knob {
namespace {
constexpr float sin120 = .8660254038f;
constexpr float inv_sqrt3 = .5773502692f;
constexpr float process_variance = .005f * .005f;  // A^2 per 50 us carrier

KNOB_IRAM bool valid_compare(CarrierCompare c) {
    // 20k65 has no pulse floor and clamps at least one phase to zero.
    return c.a >= 700 && c.b >= 700 && c.c >= 700 &&
        c.a <= CurrentObserver::half_period && c.b <= CurrentObserver::half_period &&
        c.c <= CurrentObserver::half_period &&
        (c.a == CurrentObserver::half_period || c.b == CurrentObserver::half_period ||
         c.c == CurrentObserver::half_period);
}

KNOB_IRAM float line_span(CarrierCompare c, float bus) {
    // valid_compare requires at least one all-low phase.
    constexpr float period = CurrentObserver::half_period;
    return (period - std::min(c.a, std::min(c.b, c.c))) * (bus / period);
}

KNOB_IRAM float limited_gain(float kp, float volts, Dq target, Dq input) {
    const float d = target.d - input.d, q = target.q - input.q;
    const float error2 = d * d + q * q;
    return kp * kp * error2 > volts * volts ? volts / std::sqrt(error2) : kp;
}

constexpr float quiet_span = .6f;  // V, maximum applied line-to-line voltage
}

Dq WindingFeedforward::step(Dq target, float kp, bool tracked) {
    // Estimate the changing part of the *previously limited* torque for
    // damping. At 5 kHz remove the 6 ms mean load and average the residual
    // over 0.6 ms. No differentiation of ADC noise or change to steady force.
    if (tracked) {
        mean_q_ += (target.q - mean_q_) * (1.f / 31);
        transient_q_ += .25f * (target.q - mean_q_ - transient_q_);
    } else {
        mean_q_ = target.q;
        transient_q_ = 0;
    }
    // Apply R*i immediately. Weight only the setpoint part of the P term
    // across the PWM-to-current response (15% now, 60% at 400 us,
    // 25% at 600 us). Measurement feedback and I have no extra delay.
    const float gain = std::min(kp, 3.0f);
    // Identified from the 5 kHz step response on the 22008. The first
    // useful samples see only part of the commanded PWM interval. Use
    // three bounded taps of the SETPOINT change, not a derivative of a
    // noisy measurement. At Kp=3 the transient is at most 0.45 V/axis.
    // An incomplete update flushes the edge history but preserves R*i
    // and the delayed base setpoint path during an existing hold.
    if (!tracked) { edge1_ = {}; edge2_ = {}; }
    const auto axis = [gain, tracked](float t, float t1, float t2, float t3, float& e1, float& e2) {
        const float edge = tracked ? std::clamp(t - t1, -.12f, .12f) : 0.f;
        const float lead = std::clamp(1.25f * edge - .36f * e1 + .16f * e2, -.15f, .15f);
        e2 = e1;
        e1 = edge;
        return ohms * t + gain * (.6f * (t2 - t) + .25f * (t3 - t) + lead);
    };
    const Dq ff{axis(target.d, t1_.d, t2_.d, t3_.d, edge1_.d, edge2_.d),
                axis(target.q, t1_.q, t2_.q, t3_.q, edge1_.q, edge2_.q)};
    t3_ = t2_;
    t2_ = t1_;
    t1_ = target;
    return ff;
}

float WindingFeedforward::reversal_damping() const {
    return std::clamp(.75f * transient_q_, -.05f, .05f);
}

float WindingFeedforward::back_emf(float omega_e, float dt, bool flywheel) {
    // Compensate only slow speed changes. Keep passive electrical damping
    // at the 15-32 Hz ripple measured in both directions on the 22008.
    emf_release_ = 0;
    if (!std::isfinite(omega_e) || !std::isfinite(dt) || dt <= 0) return fast_emf_ = emf_ = 0;
    const float target = std::clamp(.6f * CurrentObserver::flux * omega_e, -.6f, .6f);
    // Keep the slow attack. During a fast stop the old polarity can
    // otherwise persist for tens of ms, opposing the requested return
    // current. Only discharge the stale part toward zero. Leave a 90 mV
    // band for normal speed ripple, never accelerate an opposite demand.
    const float same_direction = emf_ < 0 ? -target : target;
    const float excess = std::max(0.f, std::abs(emf_) - std::max(0.f, same_direction) - .09f);
    const float alpha = std::min(25.f * dt, 1.f);
    const float release = std::min(250.f * dt, 1.f - alpha);
    const float drop = std::copysign(release * excess, emf_);
    // At high speed the PI supplies what the 0.6 V feedforward cap
    // leaves out. Permit a matching reduction of that stored bias only
    // on rapid deceleration. The ordinary slow filter cannot drain it.
    emf_release_ = std::clamp(drop, -.025f, .025f);
    emf_ += alpha * (target - emf_) - drop;
    if (!flywheel) { fast_emf_ = 0; return emf_; }
    // At 100 mechanical rad/s the back EMF alone is about 4.48 V. Keep
    // low-speed damping, adding just the excess over a smooth knee near
    // 17 rad/s. A short filter rejects encoder steps during acceleration;
    // never carry its old polarity or excess into a stop or reversal.
    const float e = CurrentObserver::flux * std::clamp(omega_e,
        -CurrentObserver::flywheel_speed_limit, CurrentObserver::flywheel_speed_limit);
    if (fast_emf_ * e <= 0 || std::abs(e) < std::abs(fast_emf_)) fast_emf_ = e;
    else fast_emf_ += dt / (.0015f + dt) * (e - fast_emf_);
    const float excess_v = std::max(0.f, std::abs(fast_emf_) - .675f);
    const float lift = excess_v < .25f ? 2.f * excess_v * excess_v : excess_v - .125f;
    return emf_ + std::copysign(lift, fast_emf_);
}

LowDriveFeedback::Result LowDriveFeedback::step(const CurrentEstimate& estimate, float kp,
        Dq target, Dq measured, float capacity, float omega_e) {
    // Several bad pairs can arrive interleaved with plausible seeds.
    // Avoid turning the first good-looking pair into a full-scale P kick.
    // A rejected pair can itself kick the rotor above the EKF's quiet
    // threshold (15 electrical rad/s). Keep this separate from tuning R
    // or accepting samples. At 70 rad/s the back EMF is still < 0.45 V.
    const bool low = target.d * target.d + target.q * target.q < .12f * .12f &&
                     std::abs(omega_e) < 70.f;
    if (!low || estimate.result == ObserverResult::invalid || estimate.result == ObserverResult::off) {
        reset();
        return {kp};
    }
    if (estimate.result == ObserverResult::gap) reset();
    if (low_frames_ < 10) ++low_frames_;
    if (remaining_) --remaining_;
    if (!estimate.valid()) {
        const float magnitude2 = measured.d * measured.d + measured.q * measured.q;
        // Do not let an oversized raw seed bypass the rejection guard.
        // A gap clears all history; the new pair must stand on its own.
        const bool weak_rejection = estimate.result == ObserverResult::mismatch &&
                                    (estimate.quiet_mismatch || low_frames_ == 10 || remaining_);
        if (weak_rejection || magnitude2 >= .45f * .45f) remaining_ = 20;
        if (remaining_) {
            // Both protection paths have already checked the raw samples.
            // Near the limit or in foldback, avoid driving on a bad sign.
            const float headroom = std::min(.60f, .8f * capacity);
            if (!(capacity > 0 && magnitude2 < headroom * headroom))
                return {kp, true};
        }
    }
    if (!remaining_) return {kp};
    // At 5 kHz this bounds only the P contribution for 4 ms from the
    // last rejection. Use exactly the same feedback source as the PI.
    // Leave the integrator, feedforward and current budget independent.
    const Dq actual = estimate.valid() ? estimate.dq : measured;
    return {limited_gain(kp, .020f, target, actual)};
}

CurrentFeedback::Result CurrentFeedback::step(const CurrentEstimate& estimate, float kp,
        Dq target, Dq measured, float capacity, float omega_e, bool fixed_axis) {
    const auto result = estimate.result;
    if (result == ObserverResult::off || result == ObserverResult::invalid ||
        result == ObserverResult::gap) reset();
    if (result == ObserverResult::mismatch) remaining_ = 3;
    Result adjustment{kp};
    if (fixed_axis) hold_.reset();
    else adjustment = hold_.step(estimate, kp, target, measured, capacity, omega_e);
    if (!remaining_) return adjustment;
    --remaining_;
    if (adjustment.zero || adjustment.gain < kp) return adjustment;
    // At 5 kHz, 0.6 ms covers the untrusted pair and one PWM-to-ADC
    // round trip. Keep using the same P input as the current controller.
    return {limited_gain(kp, .050f, target, estimate.valid() ? estimate.dq : measured)};
}

void CurrentObserver::reset() {
    ready_ = previous_pair_good_ = pending_weak_ = false;
    common_a_ = common_sum_ = 0;
    coverage_ = 0;
    disturbance_ = {};
    resistance_ = nominal_resistance;
}

void CurrentObserver::set_noise(const std::array<float, 3>& sigma) {
    // Keep a nonzero floor for quiet starts. A noisy channel should have less
    // influence, even if its last startup sample was close to the mean.
    for (unsigned i = 0; i < 3; ++i) {
        const float s = std::isfinite(sigma[i]) ? std::clamp(sigma[i], .014f, .12f) : .12f;
        variance_[i] = s * s;
    }
    reset();
}

void CurrentObserver::remember(const CurrentFrame& f) {
    latch_ = f.latch;
    last_us_ = f.midpoint_us - f.skew_us / 2 + f.skew_us;
    pair_ = f.pair;
    tail_ = f.tail;
    bus_ = f.bus;
    ready_ = true;
}

float CurrentObserver::reseed_limit(const CurrentFrame& f) const {
    if (!(std::abs(f.omega_e) < 15)) return 0;
    const float peak = std::max(std::max(line_span(pair_, bus_), line_span(tail_, bus_)),
                                std::max(line_span(f.before, f.bus), line_span(f.pair, f.bus)));
    // At 120 mA, 8.3 ohms consumes 1 V. Allow modest correction
    // headroom above its 1.73 V maximum line span.
    if (peak >= 2.25f) return 0;
    // The voltage vector is at most 2/3 of the line-to-line span.
    // Include headroom for low-speed EMF, ADC noise and settling.
    // This is a seed plausibility check, never an overcurrent limit.
    return std::max(.15f, .05f + peak * ((2.f / 3.f) / min_resistance));
}

void CurrentObserver::reject_weak(const CurrentFrame& f, CurrentEstimate& out) {
    reset();
    // Retain only timing and applied PWM. There is no estimate to use
    // until an independent seed and a subsequent correction are available.
    remember(f);
    ready_ = false;
    pending_weak_ = true;
    out.result = ObserverResult::mismatch;
    out.quiet_mismatch = true;
}

void CurrentObserver::seed(const CurrentFrame& f) {
    // Reset on missed carriers too. A pre-gap offset or error voltage
    // cannot substitute for observations from the new sequence.
    reset();
    // Match the legacy two-phase estimate on startup. A seed is not feedback.
    float i[3]{};
    i[f.phase[0]] = f.amps[0];
    i[f.phase[1]] = f.amps[1];
    i[3 - f.phase[0] - f.phase[1]] = -f.amps[0] - f.amps[1];
    alpha_ = i[0];
    beta_ = (i[1] - i[2]) * inv_sqrt3;
    p_ = {.0016f, 0, .0016f, 0, 0, .16f};
    remember(f);
}

void CurrentObserver::predict(CarrierCompare pwm, float bus, Vector emf, float b,
                              float process_noise, bool learn, bool burst,
                              float previous_angle, float angle_step) {
    // Trapezoidal integration of L di/dt = v - e - R i. The bilinear
    // resistance term makes the process nonlinear. The exact derivatives
    // of this discrete map form F = [a,0,da; 0,a,db; 0,0,1].
    const float decay = 1.0f - b * resistance_;
    const float d2 = decay * decay;
    float da = 0, db = 0;
    // Collapse the three consecutive carriers without a measurement into
    // one covariance update. Each voltage still acts for its own interval.
    for (int k = burst ? 0 : 2; k < 3; ++k) {
        const auto u = k == 2 ? pwm : k == 1 ? tail_ : pair_;
        const float scale = (k == 2 ? bus : bus_) * (1.0f / half_period);
        const float va = (int(u.b) + u.c - 2 * int(u.a)) * (scale * (1.0f / 3));
        const float vb = (int(u.c) - u.b) * (scale * inv_sqrt3);
        auto motor = emf;
        if (angle_step != 0) {
            // Rotate the rotor EMF back to each carrier midpoint. The
            // disturbance estimate is in stationary alpha/beta coordinates.
            // |angle| < 0.14 rad even at the extended limit and max skew.
            const float a2 = previous_angle * previous_angle;
            const float c = 1.f - .5f * a2;
            const float s = previous_angle * (1.f - a2 / 6.f);
            motor = {c * emf.a + s * emf.b, c * emf.b - s * emf.a};
            previous_angle -= angle_step;
        }
        const float next_a = decay * alpha_ + b * (va - (motor.a - disturbance_.a));
        const float next_b = decay * beta_ + b * (vb - (motor.b - disturbance_.b));
        if (learn) {
            da = decay * da - .5f * b * (alpha_ + next_a);
            db = decay * db - .5f * b * (beta_ + next_b);
        }
        alpha_ = next_a;
        beta_ = next_b;
    }
    const float a = burst ? d2 * decay : decay;
    const float noise = burst ? process_noise * (1 + d2 + d2 * d2) : process_noise;

    // P <- F P F' + Q. Store the symmetric matrix as six scalars.
    const float aa = a * a;
    if (!learn) {
        p_.aa = aa * p_.aa + noise;
        p_.ab *= aa;
        p_.bb = aa * p_.bb + noise;
        return;
    }
    const float ar = a * p_.ar + da * p_.rr;
    const float br = a * p_.br + db * p_.rr;
    p_.aa = aa * p_.aa + da * (a * p_.ar + ar) + noise;
    p_.ab = aa * p_.ab + a * da * p_.br + db * ar;
    p_.bb = aa * p_.bb + db * (a * p_.br + br) + noise;
    p_.ar = ar;
    p_.br = br;
    p_.rr = std::min(.36f, p_.rr + (burst ? .000003f : .000001f));
}

CurrentObserver::Update CurrentObserver::correct(uint8_t phase, float amps, float& innovation, bool& downweighted) {
    // One actual ADC reading with H = [cos(phi), sin(phi), 0].
    const float x = phase == 0 ? 1.0f : -.5f;
    const float y = phase == 0 ? 0.0f : (phase == 1 ? sin120 : -sin120);
    const float pa = x * p_.aa + y * p_.ab;
    const float pb = x * p_.ab + y * p_.bb;
    const float pr = x * p_.ar + y * p_.br;
    const float s = x * pa + y * pb + variance_[phase];
    innovation = amps - common_a_ - x * alpha_ - y * beta_;
    if (!(s >= .0001f && s < 2) || !std::isfinite(innovation)) return Update::invalid;
    const float energy = innovation * innovation;
    if (energy > std::max(.18f * .18f, 36.0f * s)) return Update::outlier;
    // Paired ADC disturbances can be smaller than the hard rejection
    // threshold. Inflate the innovation variance above three sigma, with
    // a floor for real voltage transients and at least 1/5 gain retained.
    // Both the state and its covariance use the same reduced gain.
    const float soft = std::max(.055f * .055f, 9.f * s);
    float variance = s;
    if (previous_pair_good_ && energy > soft) {
        variance *= std::min(5.f, energy / soft);
        downweighted = true;
    }
    const float inv = 1 / variance;
    const float ka = pa * inv, kb = pb * inv, kr = pr * inv;
    alpha_ += ka * innovation;
    beta_ += kb * innovation;
    resistance_ = std::clamp(resistance_ + kr * innovation, min_resistance, max_resistance);
    // Exact rank-one scalar measurement update. Do not count a reconstructed
    // phase again: it has no independent information.
    p_.aa -= ka * pa;
    p_.ab -= ka * pb;
    p_.bb -= kb * pb;
    p_.ar -= ka * pr;
    p_.br -= kb * pr;
    p_.rr -= kr * pr;
    return Update::accepted;
}

void CurrentObserver::observe_residuals(const CurrentFrame& f, const std::array<float, 2>& residual,
                                        float excitation) {
    // The two real samples arrive as AB, BC, CA. Only a complete
    // three-frame cycle has observed every phase in BOTH time slots.
    // In that balanced set the alpha/beta projections sum to zero. Use
    // the remaining mean innovation to track common ADC drift. This never
    // changes the offset calibration, the raw currents or trip inputs.
    float a = 0, b = 0;
    for (unsigned k = 0; k < 2; ++k) {
        const unsigned phase = f.phase[k];
        const float v = std::clamp(residual[k], -.055f, .055f);
        const uint8_t bit = 1U << (phase + 3 * k);
        if (coverage_ & bit) { coverage_ = 0; common_sum_ = 0; }
        coverage_ |= bit;
        common_sum_ += v;
        if (coverage_ == 0x3f) {
            common_a_ = std::clamp(common_a_ + (.15f / 6) * common_sum_, -.025f, .025f);
            coverage_ = 0;
            common_sum_ = 0;
        }
        // Project the differential error into stationary coordinates.
        // Do not count the unobserved third phase as another measurement.
        a += (phase == 0 ? 1.f : -.5f) * v;
        b += (phase == 0 ? 0.f : phase == 1 ? sin120 : -sin120) * v;
    }
    // Leaky disturbance observer (V/A gain). Track unmodelled voltage
    // more quickly while rotating. It affects only the NEXT prediction,
    // never the commanded voltage, R feedforward or measured integral.
    // Retain 40% of the stationary gain at zero duty so a sustained
    // differential bias still reaches the disturbance estimate.
    const float gain = .2f * (.4f + .6f * excitation) +
                       .3f * std::clamp((std::abs(f.omega_e) - 15.f) / 40.f, 0.f, 1.f);
    disturbance_.a = std::clamp(.97f * disturbance_.a + gain * a, -.2f, .2f);
    disturbance_.b = std::clamp(.97f * disturbance_.b + gain * b, -.2f, .2f);
}

bool CurrentObserver::healthy() const {
    const float minor = p_.aa * p_.bb - p_.ab * p_.ab;
    const float determinant = minor * p_.rr - p_.aa * p_.br * p_.br -
        p_.bb * p_.ar * p_.ar + 2 * p_.ab * p_.ar * p_.br;
    return std::abs(alpha_) < absolute_current_trip && std::abs(beta_) < absolute_current_trip &&
        resistance_ >= min_resistance && resistance_ <= max_resistance &&
        p_.aa > 0 && p_.aa < 1 && p_.bb > 0 && p_.bb < 1 && p_.rr > 0 && p_.rr < 1 &&
        minor > 0 && determinant > 0;
}

CurrentEstimate CurrentObserver::step(const CurrentFrame& f, bool flywheel) {
    CurrentEstimate out{};
    const float norm = f.rotor.c * f.rotor.c + f.rotor.s * f.rotor.s;
    if (f.phase[0] >= 3 || f.phase[1] >= 3 || f.phase[0] == f.phase[1] ||
        !(std::abs(f.amps[0]) < absolute_current_trip && std::abs(f.amps[1]) < absolute_current_trip) ||
        !(f.bus >= 4.5f && f.bus <= 30.0f &&
          std::abs(f.omega_e) <= (flywheel ? flywheel_speed_limit : 600.0f)) ||
        !(norm > .999f && norm < 1.001f) || f.skew_us < 45 || f.skew_us > 55 ||
        !valid_compare(f.before) || !valid_compare(f.pair) || !valid_compare(f.tail)) {
        reset();
        out.result = ObserverResult::invalid;
        return out;
    }
    // Both 32-bit clocks wrap. Check carrier continuity independently of
    // elapsed time; there is no input history for a missing control burst.
    const uint32_t first = f.midpoint_us - f.skew_us / 2;
    const uint32_t elapsed = first - last_us_;
    const bool continuous = f.latch - latch_ == 4 && elapsed >= 140 && elapsed <= 160;
    if (!ready_ || !continuous) {
        // At low drive a second outlier often follows the first. A bad
        // seed would be fed straight back at full gain and then become
        // the prior for the next correction. Reject the pair again if its
        // vector is too large for the recent line voltage. Never carry
        // this condition across a gap, a speed change or higher voltage.
        const float ceiling = pending_weak_ && continuous ? reseed_limit(f) : 0;
        if (ceiling > 0) {
            const float a = f.amps[0], b = f.amps[1];
            if (a * a + a * b + b * b > .75f * ceiling * ceiling) {
                reject_weak(f, out);
                return out;
            }
        }
        out.result = ready_ ? ObserverResult::gap : ObserverResult::seed;
        seed(f);
        return out;
    }

    // Freeze R at weak excitation and at speed where back-EMF error is
    // difficult to distinguish from winding loss. Remove cross-correlation
    // as well, so a current correction cannot move the frozen parameter.
    const float i2 = alpha_ * alpha_ + beta_ * beta_;
    const bool learn = previous_pair_good_ && i2 > .09f * .09f && i2 < .65f * .65f && std::abs(f.omega_e) < 15;
    if (!learn) p_.ar = p_.br = 0;
    const float e = flux * f.omega_e;
    const Vector emf{-e * f.rotor.s, e * f.rotor.c};
    const float dt = elapsed * (1.0e-6f / 3);
    // R cannot change until correction. Share b across the unobserved carriers.
    const float b = dt / (inductance + .5f * dt * resistance_);

    // At rest and low applied voltage the normal process noise lets
    // conversion scatter drive the estimate. Interpolate the per-carrier
    // variance from (2 mA)^2 to (5 mA)^2. Use only latched PWM and speed.
    // Either slot at 0.6 V or speed at 15 electrical rad/s restores the nominal variance.
    const float drive = std::max(line_span(f.before, f.bus), line_span(f.pair, f.bus));
    const float excitation = std::min(1.f, std::max(std::abs(f.omega_e) * (1.f / 15.f),
                                                   drive * (1.f / quiet_span)));
    const float process_noise = process_variance * (.16f + .84f * excitation);

    // Four carriers per burst. The previous pair, tail and the new
    // pre-TEZ compare cover the interval to the first ADC reading.
    const float spin = flywheel && std::abs(f.omega_e) > 105.f ? f.omega_e : 0;
    predict(f.before, f.bus, emf, b, process_noise, learn, true,
            spin * (2.5f * dt + (f.skew_us / 2) * 1e-6f), spin * dt);
    const auto first_update = correct(f.phase[0], f.amps[0], out.residual[0], out.downweighted);
    auto second_update = Update::invalid;
    if (first_update != Update::invalid) {
        const float skew = f.skew_us * 1e-6f;
        const float b_pair = skew / (inductance + .5f * skew * resistance_);
        predict(f.pair, f.bus, emf, b_pair, process_noise, learn, false);
        second_update = correct(f.phase[1], f.amps[1], out.residual[1], out.downweighted);
    }
    if (second_update == Update::invalid || !healthy()) {
        reset();
        out.result = ObserverResult::invalid;
        return out;
    }
    const bool full = first_update == Update::accepted && second_update == Update::accepted;
    if (!full) {
        // At rest an isolated ADC spike can otherwise enter P at full
        // gain. Keep just the independent good phase for one frame. This
        // never substitutes for a missing ADC frame or a protection sample.
        const int good = first_update == Update::accepted ? 0 : 1;
        constexpr float quiet2 = .06f * .06f;
        const bool quiet = i2 < quiet2 && std::abs(f.omega_e) < 15 &&
            drive < quiet_span && line_span(pair_, bus_) < quiet_span && line_span(tail_, bus_) < quiet_span;
        const bool isolated = previous_pair_good_ && first_update != second_update &&
            quiet && alpha_ * alpha_ + beta_ * beta_ < quiet2 &&
            std::abs(out.residual[good]) < .075f &&
            std::abs(f.amps[0]) < .36f && std::abs(f.amps[1]) < .36f &&
            std::abs(f.amps[0] + f.amps[1]) < .36f;
        if (!isolated) {
            if (i2 < .16f * .16f && reseed_limit(f) > 0) reject_weak(f, out);
            else {
                reset();
                out.result = ObserverResult::mismatch;
            }
            return out;
        }
    }
    if (full && !out.downweighted && previous_pair_good_ && std::abs(out.residual[0]) < .105f && std::abs(out.residual[1]) < .105f) {
        observe_residuals(f, out.residual, excitation);
    } else {
        coverage_ = 0;
        common_sum_ = 0;
        disturbance_ = {};
    }
    out.common_a = common_a_;
    out.disturbance_v = {disturbance_.a, disturbance_.b};
    previous_pair_good_ = full;
    remember(f);
    // Report dq in the rotor frame at the second observation. The HAL still
    // owns the independent midpoint-to-output angle prediction for SVPWM.
    const float delta = f.omega_e * (f.skew_us - f.skew_us / 2) * 1e-6f;
    const float c = 1 - .5f * delta * delta;
    const Dq mid = f.rotor.project(alpha_, beta_);
    out.dq = {c * mid.d + delta * mid.q, c * mid.q - delta * mid.d};
    out.alpha = alpha_;
    out.beta = beta_;
    out.resistance = resistance_;
    out.result = full ? ObserverResult::tracked : ObserverResult::single_phase;
    return out;
}
}
