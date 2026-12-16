#include "control.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace knob {
float overcurrent_threshold(float limit) {
    return std::min(peak_current_trip, limit + std::max(0.15f, limit * 0.25f));
}
float max_output_voltage(float bus_voltage) {
    if (!std::isfinite(bus_voltage) || bus_voltage < 4.5f || bus_voltage > 30.0f) return 0;
    const float span = pwm_zero_clamp ? duty_ceiling : duty_ceiling - duty_floor;
    return bus_voltage * span / 1.7320508f;
}
const char* validate(const Config& c)
{
    const float values[] = {c.bus_voltage, c.sense_gain, c.current_limit,
                           c.current_kp, c.current_ki, c.width, c.strength, c.endstop, c.damping, c.snap};
    for (float v : values) if (!std::isfinite(v)) return "non_finite";
    if (c.bus_voltage < 4.5f || c.bus_voltage > 30) return "bus_voltage_range";
    if (c.sense_gain != 0.15f && c.sense_gain != 0.3f && c.sense_gain != 0.6f && c.sense_gain != 1.2f) return "sense_gain_invalid";
    if (c.current_limit < 0.02f || c.current_limit > max_motor_current) return "current_limit_range";
    if (c.current_kp < 0 || c.current_kp > 20 || c.current_ki < 0 || c.current_ki > 1000) return "pi_range";
    if (c.width < pi / 180 || c.width > pi || c.snap < 0.5f || c.snap > 1) return "detent_range";
    if (c.strength < 0 || c.strength > max_haptic_strength || c.endstop < 0 || c.endstop > 20 || c.damping < 0 || c.damping > 0.5f) return "haptic_range";
    if (c.min_position < -10000 || c.max_position > 10000 || c.min_position > c.max_position) return "position_range";
    if (static_cast<int>(c.mode) < 0 || static_cast<int>(c.mode) >= mode_count) return "mode_invalid";
    return nullptr;
}
bool valid_calibration(const Calibration& c) {
    return c.valid && (c.direction == -1 || c.direction == 1) && c.pole_pairs == 7 &&
           std::isfinite(c.electrical_zero) && c.electrical_zero >= 0 && c.electrical_zero < tau;
}
float wrap(float a) {
    if (a >= 0 && a < tau) return a;
    if (a >= -tau && a < 0) return a + tau;
    if (a >= tau && a < 2*tau) return a - tau;
    return a - tau * std::floor(a / tau);
}
float wrap_signed(float a) { return wrap(a + pi) - pi; }
// Range-reduced ninth-order sine: <4e-6 absolute error over a turn.
// Avoid libm's flash-resident argument reduction on the 5 kHz path.
static KNOB_IRAM float fast_sin(float a) {
    float x = wrap_signed(a);
    if (x > pi*.5f) x = pi-x;
    else if (x < -pi*.5f) x = -pi-x;
    const float x2 = x*x;
    return x * (1 + x2 * (-1.0f/6 + x2 * (1.0f/120 + x2 * (-1.0f/5040 + x2/362880))));
}
static KNOB_IRAM float fast_cos(float a) { return fast_sin(a + pi*.5f); }
float phase_current(float sense_volts, float offset_volts, float gain) {
    // TI DRV8316C Fig. 8-30: current flowing out of OUTx raises SOx.
    return (sense_volts - offset_volts) / gain;
}
ParkFrame park_frame(float a) { return {fast_cos(a), fast_sin(a)}; }
Dq park(const std::array<float, 3>& i, ParkFrame frame) {
    // Remove common-mode sensor offset before Clarke transformation.
    const float alpha = (2 * i[0] - i[1] - i[2]) / 3;
    const float beta = (i[1] - i[2]) / 1.7320508f;
    return frame.project(alpha, beta);
}
Dq park(const std::array<float, 3>& i, float a) { return park(i, park_frame(a)); }
std::array<float, 3> svpwm(Dq v, float a, float bus) {
    if (!std::isfinite(v.d) || !std::isfinite(v.q) || !std::isfinite(a) ||
        !std::isfinite(bus) || bus < 4.5f || bus > 30.0f)
        return {duty_floor, duty_floor, duty_floor};
    // Avoid overflow before the overmodulation limiter, even for finite but
    // extreme requests. Any vector this large already exceeds the hexagon;
    // uniform pre-scaling preserves its direction and final duty ratios.
    const float magnitude = std::max(std::abs(v.d), std::abs(v.q));
    if (magnitude > bus) { v.d = v.d / magnitude * bus; v.q = v.q / magnitude * bus; }
    a = wrap(a);
    if (!std::isfinite(a) || a < 0 || a >= tau) return {duty_floor, duty_floor, duty_floor};
    const float alpha = v.d * fast_cos(a) - v.q * fast_sin(a);
    const float beta = v.d * fast_sin(a) + v.q * fast_cos(a);
    std::array<float, 3> phases{alpha, -0.5f * alpha + 0.8660254f * beta, -0.5f * alpha - 0.8660254f * beta};
    const auto [lo, hi] = std::minmax_element(phases.begin(), phases.end());
    const float minimum = *lo, span = *hi - minimum;
    if constexpr (pwm_zero_floor) {
        // Discontinuous SVPWM (DPWM0): put the entire zero-vector dwell at
        // 000. Common-mode subtraction preserves every phase difference and
        // maximizes low-side conduction. Scale over-range vectors uniformly
        // to the selected sampling ceiling without imposing a pulse floor.
        const float scale = span > bus * duty_ceiling ? duty_ceiling / span : 1.0f / bus;
        for (float& phase : phases) phase = std::clamp((phase - minimum) * scale, 0.0f, duty_ceiling);
        return phases;
    }
    if constexpr (pwm_zero_clamp) {
        // Clamp the minimum phase low when both remaining pulses are long
        // enough. Near a sector boundary, shift all three pulses up instead;
        // this avoids creating a nonzero pulse shorter than duty_floor.
        // Re-evaluate the middle pulse AFTER over-range scaling so a large,
        // narrow vector cannot accidentally create a sub-minimum pulse.
        const float middle = std::max(std::min(phases[0], phases[1]),
                                      std::min(std::max(phases[0], phases[1]), phases[2]));
        float scale = span > bus * duty_ceiling ? duty_ceiling / span : 1 / bus;
        const float offset = (middle - minimum) * scale >= duty_floor ? 0 : duty_floor;
        if (offset && span > bus * (duty_ceiling - duty_floor))
            scale = (duty_ceiling - duty_floor) / span;
        for (float& phase : phases) {
            const float pulse = offset + (phase - minimum) * scale;
            phase = pulse == 0 ? 0 : std::clamp(pulse, duty_floor, duty_ceiling);
        }
        return phases;
    }
    const float scale = span > bus * (duty_ceiling - duty_floor) ? (duty_ceiling - duty_floor) / span : 1 / bus;
    // Space vector common-mode injection: only line-to-line voltages matter.
    // Bias the zero vector toward 000 to retain the low-side sampling window.
    for (float& phase : phases) phase = std::clamp(duty_floor + (phase - minimum) * scale, duty_floor, duty_ceiling);
    return phases;
}
float Pi::step(float e, float dt, float kp, float ki, float limit, float feedforward) {
    if (!std::isfinite(e) || !std::isfinite(dt) || !std::isfinite(feedforward) || dt <= 0 || limit <= 0) { reset(); return 0; }
    const float candidate = std::clamp(integral_ + e * ki * dt, -limit, limit);
    const float raw = feedforward + e * kp + candidate;
    if (std::abs(raw) <= limit || raw * e < 0) integral_ = candidate;
    return std::clamp(feedforward + e * kp + integral_, -limit, limit);
}
void Pi::unwind(float signed_voltage) {
    // A decreasing load voltage may only remove a like-signed integral.
    // Never preload the opposite direction or increase its magnitude.
    if (integral_ > 0 && signed_voltage > 0) integral_ -= std::min(integral_, signed_voltage);
    if (integral_ < 0 && signed_voltage < 0) integral_ -= std::max(integral_, signed_voltage);
}
void Pi::transfer(float difference, float limit) {
    integral_ = std::clamp(integral_ + difference, -limit, limit);
}
void CurrentLoop::track_emf(float voltage, float limit, bool flywheel) {
    // Switching policies must not add the new model voltage to the bias
    // already learned by the q PI. Never mask a real change in velocity.
    if (have_emf_ && flywheel != flywheel_) q_.transfer(last_emf_ - voltage, limit);
    flywheel_ = flywheel;
    have_emf_ = true;
    last_emf_ = voltage;
}
Dq CurrentLoop::step(Dq error, float dt, float kp, float ki, float limit, Dq feedforward) {
    // Regulate flux first, then give torque the remaining voltage circle.
    // Each PI sees its actual available voltage, retaining anti-windup.
    const float d = d_.step(error.d, dt, kp, ki, limit, feedforward.d);
    const float q_limit = std::sqrt(std::max(0.0f, limit * limit - d * d));
    return {d, q_.step(error.q, dt, kp, ki, q_limit, feedforward.q)};
}
bool QuietOutput::step(bool zero_intent, float velocity, float dt) {
    if (!zero_intent || !std::isfinite(velocity) || !std::isfinite(dt) || dt <= 0 || dt > .002f) {
        reset(); return false;
    }
    const float speed = std::abs(velocity);
    if (quiet_) {
        if (speed > .7f) reset();
    } else {
        idle_s_ = speed < .25f ? idle_s_ + dt : 0;
        if (idle_s_ >= .02f) quiet_ = true;
    }
    return quiet_;
}
void CurrentLimiter::configure(float limit) {
    budget_ = std::clamp(budget_, 0.0f, limit);
    capacity_ = std::min(capacity_, budget_);
}
float CurrentLimiter::step(float requested, Dq measured, float phase_peak, float limit, float dt) {
    if (!std::isfinite(requested) || !std::isfinite(measured.d) || !std::isfinite(measured.q) ||
        !std::isfinite(phase_peak) || !std::isfinite(limit) || limit <= 0 || limit > max_motor_current ||
        !std::isfinite(dt) || dt <= 0 || dt > .002f) { reset(0); return 0; }
    configure(limit);
    const float peak = std::max(phase_peak, std::sqrt(measured.d * measured.d + measured.q * measured.q));
    // Fast foldback on measured excess, slow recovery with hysteresis. The PI
    // continues regulating; crossing the operating limit does not disable PWM.
    if (peak > limit) budget_ = std::max(0.0f, budget_ - (peak - limit) * dt / .002f);
    else if (peak < limit * .9f) budget_ = std::min(limit, budget_ + limit * dt / .1f);
    // Reserve current for measured d-axis error, rather than clamping Iq alone.
    capacity_ = std::sqrt(std::max(0.0f, budget_ * budget_ - measured.d * measured.d));
    const float desired = std::clamp(requested, -capacity_, capacity_);
    // Follow the available current immediately, including release/reversal.
    // Measured-current foldback still bounds the target; an extra slew would
    // flatten short detent pulses as the requested peak current increases.
    limited_ = std::abs(requested) >= limit - 1e-5f ||
        budget_ < limit - 1e-5f || std::abs(desired - requested) > 1e-5f;
    return desired;
}
static KNOB_IRAM float smooth_unit(float value) {
    const float x = std::clamp(value, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}
bool AngleTracker::update(float a, float dt) {
    if (!std::isfinite(a) || !std::isfinite(dt) || dt <= 0 || dt > 0.02f) return false;
    a = wrap(a);
    if (!ready_) {
        previous_ = continuous_ = a;
        ready_ = true; return true;
    }
    const float delta = wrap_signed(a - previous_);
    if (std::abs(delta) > std::max(0.15f, 240.0f * dt)) return false;
    if (a - previous_ > pi) --turns_;
    else if (a - previous_ < -pi) ++turns_;
    continuous_ = turns_ * tau + a;
    const float measured_velocity = delta / dt;
    sample_velocity_ = measured_velocity;
    velocity_ += (dt / (0.01f + dt)) * (measured_velocity - velocity_);
    // Damping and positive-work limiting must follow a reversal promptly.
    // Keep the quieter 10 ms estimate for telemetry and speed-envelope gating.
    // A 2 ms filter delayed elastic damping enough to sustain a ~100 Hz
    // reversal on the unloaded rotor. At the 2.5 kHz encoder cadence, 0.5 ms
    // follows that reversal while still smoothing encoder quantization.
    haptic_velocity_ += (dt / (0.0005f + dt)) * (measured_velocity - haptic_velocity_);
    // A signed average can cancel almost completely during a reversal in
    // one detent. Track speed magnitude with fast attack and 30 ms decay.
    // Do not propagate subnormal speeds through the observer indefinitely
    // after the encoder comes to rest. One SSI code per second is 0.00038.
    if (std::abs(haptic_velocity_) < 1e-6f) haptic_velocity_ = 0;
    if (std::abs(velocity_) < 1e-6f) velocity_ = 0;
    const float decay = 1 - dt / .030f;
    positive_ = std::max(haptic_velocity_, positive_ * decay);
    negative_ = std::max(-haptic_velocity_, negative_ * decay);
    if (positive_ < 1e-6f) positive_ = 0;
    if (negative_ < 1e-6f) negative_ = 0;
    detent_speed_ = std::max(positive_, negative_);
    // Both signs must be present for this to rise. A continuous spin
    // should not be confused with oscillation inside one position.
    reversal_speed_ = std::min(positive_, negative_);
    // Lead damping at reversal. A longer low-speed averaging window
    // adds over a millisecond of phase lag during small oscillations.
    const float weight = smooth_unit((detent_speed_ - 1.25f) / 2.f);
    damping_velocity_ = haptic_velocity_ + weight * std::clamp(measured_velocity - haptic_velocity_, -4.f, 4.f);
    previous_ = a;
    return true;
}
float AngleTracker::haptic_angle(float horizon) const {
    return continuous_ + haptic_velocity_ * std::clamp(horizon, 0.0f, .002f);
}
void SettlingMonitor::update(float angle, float dt) {
    if (!std::isfinite(angle) || !std::isfinite(dt) || dt <= 0 || dt > .02f) { reset(); return; }
    if (!ready_) { minimum_ = maximum_ = angle; ready_ = true; }
    minimum_ = std::min(minimum_, angle); maximum_ = std::max(maximum_, angle);
    if (maximum_ - minimum_ >= .015f) quiet_windows_ = 0;
    elapsed_ += dt;
    if (elapsed_ >= .1f) {
        quiet_windows_ = maximum_ - minimum_ < .015f ? std::min(2U, quiet_windows_ + 1) : 0;
        elapsed_ = 0; minimum_ = maximum_ = angle;
    }
}
void Haptics::reconfigure(const Config& previous, const Config& next, float angle) {
    if (previous.mode != next.mode) {
        reset(angle, std::clamp(0, next.min_position, next.max_position));
    } else if (previous.width != next.width || previous.min_position != next.min_position ||
               previous.max_position != next.max_position) {
        reset(angle, next.mode == Mode::bounded ?
              std::clamp(position_, next.min_position, next.max_position) : position_);
    } else if (previous.strength != next.strength || previous.damping != next.damping ||
               previous.snap != next.snap || previous.endstop != next.endstop) {
        capture_.reset();
        spring_reversal_ = 0;
    }
}
float HapticTransition::step(float requested, float limit, float dt, bool keep_previous) {
    if (!std::isfinite(requested) || !std::isfinite(limit) || limit <= 0 ||
        !std::isfinite(dt) || dt <= 0 || dt > .002f) { reset(); return 0; }
    requested = std::clamp(requested, -limit, limit);
    if (remaining_ > 0) {
        // A stop or reversal can coincide with live tuning. Retain the
        // ramp for a new request, but never replay the previous torque.
        if (!keep_previous) start_ = 0;
        remaining_ = std::max(0.0f, remaining_ - dt);
        const float mix = 1.0f - remaining_ / .020f;
        output_ = std::clamp(start_ + mix * (requested - start_), -limit, limit);
    } else output_ = requested;
    return output_;
}
bool HapticSpeedLimiter::resuming(float velocity, float dt) const {
    return paused_ && scale_ == 0 && std::abs(velocity) <= haptic_resume_speed &&
           dt > 0 && dt <= .002f && quiet_s_ + dt >= haptic_resume_hold_s;
}
float HapticSpeedLimiter::step(float requested, float velocity, float limit, float dt) {
    if (!std::isfinite(requested) || !std::isfinite(velocity) ||
        !std::isfinite(limit) || limit <= 0 || limit > max_motor_current ||
        !std::isfinite(dt) || dt <= 0 || dt > .002f) {
        scale_ = 0; paused_ = true; quiet_s_ = 0; return 0;
    }
    const float speed = std::abs(velocity);
    if (speed >= haptic_speed_cutoff) { paused_ = true; quiet_s_ = 0; }
    if (paused_) {
        if (resuming(velocity, dt)) { paused_ = false; quiet_s_ = 0; }
        else quiet_s_ = speed <= haptic_resume_speed ? quiet_s_ + dt : 0;
    }
    // Smoothstep has zero slope at both ends of the fade band. Hysteresis
    // keeps a fast spin quiet. Require settled low speed, not a brief reversal,
    // before restoring detent/spring energy; recovering at 25 rad/s can kick.
    const float x = std::clamp((speed - haptic_fade_start) /
                              (haptic_speed_cutoff - haptic_fade_start), 0.0f, 1.0f);
    const float desired = paused_ ? 0.0f : 1.0f - x * x * (3.0f - 2.0f * x);
    scale_ = std::clamp(scale_ + std::clamp(desired - scale_,
                        -dt / haptic_fade_out_s, dt / haptic_fade_in_s), 0.0f, 1.0f);
    // Clamp before scaling so saturated endstops/springs also fade to zero.
    return std::clamp(requested, -limit, limit) * scale_;
}
float DetentCapture::release_turns(float angle, float& center, bool at_positive_stop, bool at_negative_stop) {
    const float error = angle - center;
    if (!std::isfinite(error) || !((at_positive_stop && error >= tau) ||
                                  (at_negative_stop && error <= -tau))) return 0;
    // An unloaded rotor can coast many turns beyond the last position
    // with feedback muted. Never motor all the way back through those
    // turns. Nothing changes for a partial turn or motion into the range.
    const float turns = std::floor(std::abs(error) / tau);
    center += std::copysign(std::min(turns * tau, std::abs(error)), error);
    reset();
    return turns;
}
void DetentCapture::update(DetentResponse& response, bool crossed, float dt, bool centered) {
    if (!response.shaped || !(dt > 0 && dt <= .02f)) { reset(); return; }
    if (crossed) { reset(); fraction_ = 0; }
    // A high-gain spring held off center can excite itself every time the
    // speed peaks decay. Keep its lower slope for this contact. Restore
    // the user's gain only in the inner ramp or on a new crossing.
    if (response.ripple_reduction > .04f) derated_ = true;
    else if (centered) derated_ = false;
    response.strength_limit = std::min(response.strength_limit, strength_limit());
    response.capture = smooth_unit(fraction_);
    fraction_ = std::min(1.f, fraction_ + dt / .0018f);
}
float DetentCapture::stabilize(float request, const DetentResponse& response, float dt) {
    if (!response.shaped || !(dt > 0 && dt <= .002f)) { average_ = 0; return request; }
    // Preserve the local holding current while attenuating the alternating
    // part. A zero or reversed request cannot keep an old force alive.
    const float limit = response.current_limit;
    average_ += (dt / (.024f + dt)) * (std::clamp(request, -limit, limit) - average_);
    // The slow mean would also remove viscous damping. Restore that part
    // promptly, including a bounded correction for delayed torque response.
    const float trim = average_ * request > 0 ? .08f : .04f;
    const float change = std::clamp(average_ - request, -trim, trim) - response.ripple_damping;
    // Apply the blend after bounding the correction, retaining at least
    // 12% of even a tiny reversed request. Exact zero stays zero.
    const float bounded = request < 0 ? std::clamp(change, 2 * request, -request)
                                      : std::clamp(change, -request, 2 * request);
    return request + response.ripple_reduction * bounded;
}
DetentResponse winding_detent_response(float strength, float limit, float detent_speed, float velocity_fast,
                                       float damping_velocity, float reversal_speed, float width) {
    // The fast winding response exposes the delay of the sampled spring.
    // Compensate with viscous damping proportional to stiffness. Cap the
    // extra D term so fine/high-gain detents don't amplify velocity noise.
    const float speed = std::max(std::abs(detent_speed), std::abs(velocity_fast));
    const float reversing = smooth_unit((reversal_speed - .8f) / 1.4f);
    const float damping = std::min(.0125f + .0025f * smooth_unit((speed - 2.f) / 4.f),
                                   .013f + .0001f * strength);
    const float blend = smooth_unit((speed - 5.0f) / 10.0f);
    // Advance only the damping component at reversal. Leave angle prediction,
    // assist limits and speed gating on the filtered estimates.
    const float lead = std::clamp(damping_velocity - velocity_fast, -4.f, 4.f);
    // A repeated reversal in a 1 degree detent can oscillate at 100 Hz
    // without passing 6 rad/s. Limit stiffness independently of the
    // fast-spin envelope until one sign of the motion has decayed.
    const float moving_limit = 120.f / std::clamp(speed, 120.f / max_haptic_strength, 5.f);
    // In a wide detent, unloading the 20 A/rad spring at every small
    // reversal causes a second kick as the grip pushes it back. Keep its
    // slope at low speed, tapering this support away for impacts.
    const float wide = smooth_unit((width * (180.f / pi) - 1.f) * .5f);
    const float support = 5.5f + 14.5f * wide * smooth_unit((7.f - speed) * .2f);
    float strength_limit = std::min(moving_limit, std::max(support, 5.5f / std::max(.0055f, reversing)));
    // At one degree the rotor can traverse the entire center ramp during
    // a single mechanical response. Avoid restoring the full gain at the
    // turning point of each small oscillation. No effect at >= 3 degrees.
    if (width < pi / 60) {
        const float pitch = std::max(0.f, width * (180.f / pi) - 1);
        strength_limit = std::min(strength_limit, 12.f + 125.f * pitch * pitch * pitch);
    }
    // Bound a fast impact before the slow speed gate starts to fade.
    // The 30 ms speed envelope stays high through the first reversal.
    const float moving = limit - std::max(0.f, limit - .35f) * blend;
    DetentResponse r;
    r.shaped = true;
    r.damping_floor = damping;
    r.current_limit = moving - std::max(0.f, moving - .22f) * smooth_unit((speed - 15) * .125f);
    r.spring_limit = r.current_limit;
    // Use half the selected slope in a soft detent. This matches the
    // inner 2.5 A/rad wall of the 60 degree switch without increasing
    // the inner spring on already stiff or fine detents.
    r.center_strength = std::min(3.5f, strength * .5f);
    r.velocity_lead = lead;
    r.strength_limit = strength_limit;
    r.return_scale = 1 - .4f * reversing;
    r.ripple_reduction = .88f * smooth_unit((reversal_speed - .12f) * 4.f) * smooth_unit((8.f - speed) * .5f);
    r.ripple_damping = .018f * (velocity_fast + .8f * lead);
    return r;
}
static KNOB_IRAM float restoring_limit(float error, float velocity, const DetentResponse& r) {
    // An instantaneous velocity-dependent spring ceiling can modulate
    // holding current by hundreds of mA within a single oscillation.
    const float closing = error < 0 ? std::max(r.positive_speed, velocity)
                                    : std::max(r.negative_speed, -velocity);
    const float returning = smooth_unit((closing - .3f) / 5.f);
    // A wide switch travels much farther after the snap. Supply more
    // attraction only while there is at least 0.1 rad of braking room.
    const float approach = .22f + .095f * smooth_unit((std::abs(error) - .1f) / .15f);
    const float assist = std::min(r.spring_limit, approach) * r.return_scale;
    return r.spring_limit + returning * (assist - r.spring_limit);
}
float detent_current(float error, float velocity, float width, float strength, float damping,
                     const DetentResponse& response) {
    const float dead_zone = std::min(width * .2f, pi / 180);
    // A shallower inner spring engages before the strong outer ramp.
    // Retain a truly quiet center and the configured snap thresholds.
    const float offset = std::abs(error);
    const float spring = std::max(std::min(strength, response.strength_limit) * std::max(0.0f, offset - dead_zone),
                                  response.center_strength * (offset - .2f * dead_zone));
    if (offset <= dead_zone && spring == 0 && std::abs(velocity) <= .05f) return 0;
    const float viscous = std::max(damping, response.damping_floor) * velocity + response.damping_correction();
    if (!response.shaped) return -std::copysign(spring, error) - viscous;
    // A clipped sum K*x+D*v loses all damping while K*x exceeds the
    // available winding voltage. Bound the spring first, leaving D active.
    // Only reduce the spring further when it would add mechanical energy.
    const float attraction = std::min(spring, restoring_limit(error, velocity, response)) * response.capture;
    const float braking = std::max(0.f, .019f - std::max(damping, response.damping_floor));
    return -std::copysign(attraction, error) - viscous - braking * smooth_unit((std::abs(velocity) - 2) / 5) * velocity;
}
float endstop_current(float error, float velocity, float width, float stiffness, float damping,
                      float inner_damping, const DetentResponse& response) {
    if (!response.shaped) return -stiffness * error - damping * velocity;
    if (stiffness == 0 && damping == 0) return 0;
    // A deep overtravel can last many turns. A spring ceiling that
    // follows instantaneous closing speed looks like extra derivative
    // gain and can excite the sampled loop. Use the peak speed toward
    // this wall's center instead. Keep full static and outward force.
    const float closing = error < 0 ? std::max(response.positive_speed, velocity)
                                    : std::max(response.negative_speed, -velocity);
    const float returning = smooth_unit((closing - .6f) / 2.4f);
    const float assist = std::min(response.spring_limit, .105f);
    const float ceiling = response.spring_limit + returning * (assist - response.spring_limit);
    // The last detent has an inner dead zone on one side and a wall on
    // the other. Soften this slope change near its center. The full configured
    // stiffness is back within one degree (less at a fine pitch). A wall
    // without a terminal detent retains its independent spring law.
    if (response.center_strength > 0 && stiffness > 2.5f) {
        const float distance = std::abs(error) / std::min(pi / 180, .2f * width);
        stiffness = 2.5f + (stiffness - 2.5f) * smooth_unit((distance - .25f) * (4.f / 3));
    }
    const float restoring = std::clamp(-stiffness * error, -ceiling, ceiling);
    // Limit the velocity gain on the return stroke. The lead term uses
    // only the last encoder interval and is bounded independently.
    const float gain = damping + returning * (std::min(damping, .018f) - damping);
    const float wall = gain * velocity + std::min(gain, .010f) * response.velocity_lead;
    if (response.center_strength == 0) return restoring - wall;
    // A terminal detent shares its center with the wall. Blend damping
    // continuously across that center. Smooth modes keep their own D.
    const float outside = smooth_unit(std::abs(error) / std::min(.035f, .2f * width));
    const float inner = std::max(inner_damping, response.damping_floor);
    const float center = inner * velocity + response.damping_correction() +
        std::max(0.f, .019f - inner) * smooth_unit((std::abs(velocity) - 2) / 5) * velocity;
    return restoring - (center + outside * (wall - center));
}
float limit_haptic_current(float requested, float velocity, float limit, bool elastic) {
    float iq = std::clamp(requested, -limit, limit);
    if (iq * velocity > 0) {
        const float start = elastic ? 10.0f : detent_assist_fade_start;
        const float stop = elastic ? 25.0f : detent_assist_cutoff;
        iq *= std::clamp((stop - std::abs(velocity)) / (stop - start), 0.0f, 1.0f);
    }
    return iq;
}
float Haptics::release_endstop(const Config& c, float angle) {
    if (c.mode != Mode::bounded) return 0;
    return capture_.release_turns(angle, center_, position_ == c.max_position, position_ == c.min_position);
}
float Haptics::step(const Config& c, float angle, float velocity, DetentResponse response, float dt) {
    if (!std::isfinite(angle) || !std::isfinite(velocity)) return 0;
    // Always track detents, even while the common speed limiter mutes torque.
    float error = angle - center_;
    // Catch up multiple detents without an unbounded loop or integer overflow.
    // The velocity prediction may move the force but cannot count a
    // crossing until a physical encoder sample confirms it.
    const int previous_position = position_;
    const float observed = error - response.angle_lead;
    const float excess = std::abs(observed) - c.width * c.snap;
    if (excess > 0 && c.mode != Mode::spring) {
        // Strictly crossing the threshold advances a detent. At an exact
        // multi-pitch threshold, floor()+1 would advance one extra detent.
        int steps = static_cast<int>(std::min(1000.0f, std::ceil(excess / c.width)));
        if (observed < 0) steps = -steps;
        int next = std::clamp(position_ + steps, -1000000, 1000000);
        if (c.mode == Mode::bounded) next = std::clamp(next, c.min_position, c.max_position);
        center_ += (next - position_) * c.width;
        position_ = next;
        error = angle - center_;
    }
    capture_.update(response, position_ != previous_position, dt,
                    std::abs(error) < std::min(.1f * c.width, pi / 360));
    const bool endstop = c.mode == Mode::bounded && ((position_ == c.min_position && error < 0) || (position_ == c.max_position && error > 0));
    // Springs and endstops retain their own minimum return damping.
    const float damping = c.mode == Mode::spring || endstop ? std::max(c.damping, elastic_min_damping) : c.damping;
    const float limit = c.mode == Mode::free ? c.current_limit : std::min(c.current_limit, response.current_limit);
    float iq = -damping * velocity;
    if (c.mode == Mode::spring) {
        response.center_strength = 0;
        float stiffness = c.strength;
        float drag = damping;
        // On the unloaded 22008 the sampled spring can sustain a ~110 Hz
        // reversal near center, much larger than the cogging signal. Reduce
        // only its dynamic inner slope after motion in BOTH directions.
        // Keep the spring origin, static slope and outer return unchanged.
        if (response.shaped && dt > 0 && dt <= .002f && stiffness > 5.5f) {
            const float reversing = std::min(response.positive_speed, response.negative_speed);
            spring_reversal_ = std::max(spring_reversal_ * (1 - dt / .15f),
                                        smooth_unit((reversing - .15f) * 4));
            const float inner = smooth_unit((.050f - std::abs(error)) / .025f);
            const float reduction = spring_reversal_ * inner;
            stiffness = std::min(stiffness, 5.5f / std::max(5.5f / max_haptic_strength, reduction));
            // Excess derivative gain also oscillates on this unloaded rotor
            // as the speed peaks decay. Recover damping with the stiffness.
            drag += smooth_unit(3 * reduction) * (.014f - drag);
        } else spring_reversal_ = 0;
        iq = endstop_current(angle - origin_, velocity, c.width, stiffness, drag, drag, response);
    } else if (endstop) iq = endstop_current(error, velocity, c.width, c.endstop, damping, c.damping, response);
    else if (c.mode != Mode::free) {
        if (c.strength == 0) response = {};
        iq = detent_current(error, velocity, c.width, c.strength, damping, response);
    }
    if (c.mode == Mode::detents || c.mode == Mode::bounded)
        iq = capture_.stabilize(iq, response, dt);
    // Same assist attenuation and current ceiling for old and new detents.
    iq = limit_haptic_current(iq, velocity, limit, c.mode == Mode::spring || endstop);
    return iq;
}
} // namespace knob
