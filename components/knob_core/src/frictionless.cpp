// Hold logic adapted from the user-provided m5-rollercan_smart-knob firmware,
// MyFile/src/frictionless_hold.c. Wrapper timing and units follow this 5 kHz app.
#include "frictionless.hpp"
#include "flywheel.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace knob {
namespace frictionless_detail {
using std::isfinite;
static KNOB_IRAM float clampf(float value, float low, float high)
{
    return std::clamp(value, low, high);
}

FrictionlessHoldConfig frictionless_hold_default_config(void)
{
    return FrictionlessHoldConfig{
        .kp_a_per_rad_s = 0.016f,
        .ki_a_per_rad = 0.024f,
        // This ESP32 motor needs up to ~81 mA commanded current through
        // measured low-speed troughs; the reference's 24 mA extra budget
        // capped loss-feedforward + correction near 52 mA and stalled.
        // 60 mA bounds extra assistance/opposing correction, not sustained
        // measured winding current. The available total budget still wins.
        // A 100 mA experiment did not cure the 5 rad/s stopping boundary.
        .extra_current_limit_a = 0.060f,
        .start_velocity_rad_s = 0.6f,
        .stop_velocity_rad_s = 0.2f,
        .acceleration_tau_s = 0.020f,
        .gesture_acceleration_rad_s2 = 80.0f,
        .gesture_delta_rad_s = 0.8f,
        .gesture_confirm_s = 0.012f,
        .gesture_arm_error_rad_s = 0.7f,
        .gesture_arm_s = 0.120f,
        .restart_delay_s = 0.040f,
        .startup_trend_tau_s = 0.080f,
        .clutch_error_rad_s = 0.8f,
        .clutch_current_a = 0.006f,
        .clutch_confirm_s = 0.100f,
        .clutch_fast_current_a = 0.016f,
        .clutch_fast_confirm_s = 0.020f,
        .clutch_current_tau_s = 0.040f,
        .unload_limit = .80f,
    };
}

void frictionless_hold_reset(FrictionlessHoldState *state)
{
    if (state != NULL) {
        *state = {};
    }
}

static KNOB_IRAM bool config_valid(const FrictionlessHoldConfig *config)
{
    if (config == NULL) {
        return false;
    }
#define VALID_NONNEGATIVE(field) (isfinite(config->field) && config->field >= 0.0f)
#define VALID_POSITIVE(field) (isfinite(config->field) && config->field > 0.0f)
    const bool valid =
        VALID_NONNEGATIVE(kp_a_per_rad_s) &&
        VALID_NONNEGATIVE(ki_a_per_rad) &&
        VALID_NONNEGATIVE(extra_current_limit_a) &&
        VALID_POSITIVE(start_velocity_rad_s) &&
        VALID_NONNEGATIVE(stop_velocity_rad_s) &&
        config->start_velocity_rad_s > config->stop_velocity_rad_s &&
        VALID_POSITIVE(acceleration_tau_s) &&
        VALID_POSITIVE(gesture_acceleration_rad_s2) &&
        VALID_POSITIVE(gesture_delta_rad_s) &&
        VALID_POSITIVE(gesture_confirm_s) &&
        VALID_POSITIVE(startup_trend_tau_s) &&
        VALID_POSITIVE(gesture_arm_error_rad_s) && VALID_POSITIVE(gesture_arm_s) &&
        VALID_NONNEGATIVE(restart_delay_s) &&
        VALID_POSITIVE(clutch_error_rad_s) && VALID_POSITIVE(clutch_current_a) &&
        VALID_POSITIVE(clutch_confirm_s) && VALID_POSITIVE(clutch_fast_current_a) &&
        VALID_POSITIVE(clutch_fast_confirm_s) && VALID_POSITIVE(clutch_current_tau_s) &&
        VALID_NONNEGATIVE(unload_limit) && config->unload_limit <= .80f;
#undef VALID_NONNEGATIVE
#undef VALID_POSITIVE
    return valid;
}

static KNOB_IRAM void clear_goal(FrictionlessHoldState *state)
{
    state->reference_velocity_rad_s = 0.0f;
    state->integral_current_a = 0.0f;
    state->correction_current_a = 0.0f;
    state->output_current_a = 0.0f;
    state->phase_elapsed_s = 0.0f;
    state->window_s = state->window_angle = state->previous_mean = 0;
    state->blocks = 0;
    state->fast_windows = false;
    state->touch_error = state->away_s = state->unload = state->feedback_weight = state->recovery_s = 0;
    state->gesture_elapsed_s = 0.0f;
    state->gesture_start_velocity_rad_s = 0.0f;
    state->gesture_arm_elapsed_s = 0.0f;
    state->gesture_direction = 0;
    state->gesture_ready = false;
    state->settled_integral_current_a = 0.0f;
    state->filtered_correction_current_a = 0.0f;
    state->clutch_elapsed_s = 0.0f;
    state->clutch_trend_elapsed_s = 0.0f;
    state->clutch_trend_direction = 0;
    state->yield_bias_current_a = 0.0f;
}

static KNOB_IRAM void capture(FrictionlessHoldState *state, float velocity, float bias = 0)
{
    clear_goal(state);
    state->phase = FRICTIONLESS_HOLD_TRACK;
    state->feedback_weight = 0;
    state->integral_current_a = state->settled_integral_current_a = bias;
    state->filtered_correction_current_a = bias;
    state->reference_velocity_rad_s = velocity;
    state->direction = velocity > 0.0f ? 1 : -1;
}

// Test the first six 19 ms blocks of a departure. The inner four give
// the new speed. At 3 Hz, the two outer block means of a sine sum to
// cos(2.5*w*T)/cos(.5*w*T) ~ 0.636 times the central pair. Require a
// flatter profile. Faster lobes turn back or fail the inner spread test.
static KNOB_IRAM bool new_plateau(FrictionlessHoldState *state, float error, float dt)
{
    if (fabsf(state->away_s) < .001f || !state->gesture_ready) {
        state->window_s = state->window_angle = state->previous_mean = 0;
        state->blocks = 0;
        return false;
    }
    if (state->blocks >= 6) return false;
    // A slow ramp can pass the curvature test too. Let the sustained
    // gesture path follow it instead of repeatedly capturing on the ramp.
    if (state->blocks == 0 && state->window_s == 0 &&
        (fabsf(state->acceleration_rad_s2) < 8.f || state->acceleration_rad_s2 * error >= 0)) {
        state->blocks = 6;
        return false;
    }
    state->window_angle += error * dt;
    state->window_s += dt;
    if (state->window_s < .019f) return false;
    const float mean = state->window_angle / state->window_s;
    state->window_s = state->window_angle = 0;
    const unsigned i = state->blocks++;
    if (i == 0) state->plateau_score = mean;
    if (i == 2 || i == 3) state->plateau_score -= .66f * mean;
    if (i > 0 && i < 5) {
        state->previous_mean += mean * .25f;
        state->block_min = i == 1 ? mean : std::min(state->block_min, mean);
        state->block_max = i == 1 ? mean : std::max(state->block_max, mean);
    }
    if (i != 5) return false;
    const float shift = fabsf(state->previous_mean);
    return shift >= .68f && state->block_max - state->block_min <= std::clamp(.38f * shift, .63f, .80f) &&
           (state->plateau_score + mean) * state->previous_mean > 0;
}

static KNOB_IRAM bool gesture_confirmed(FrictionlessHoldState *state,
                              const FrictionlessHoldConfig *config,
                              float dt)
{
    const float trend_velocity = state->capture_velocity_rad_s;
    const float error = state->reference_velocity_rad_s - trend_velocity;
    if (!state->gesture_ready) {
        /* Do not interpret startup/model settling as a new hand gesture. */
        if (fabsf(state->reference_velocity_rad_s - state->capture_velocity_rad_s) <=
            config->gesture_arm_error_rad_s) {
            state->gesture_arm_elapsed_s += dt;
            if (state->gesture_arm_elapsed_s >= config->gesture_arm_s) {
                state->gesture_ready = true;
                state->settled_integral_current_a = state->integral_current_a;
            }
        } else {
            state->gesture_arm_elapsed_s = 0.0f;
        }
        return false;
    }

    const float acceleration = state->capture_acceleration_rad_s2;
    const int8_t direction = acceleration > 0.0f ? 1 : -1;
    /* Require sustained acceleration AWAY from the frozen reference plus a
       sizable same-direction velocity change within that episode. Periodic
       cogging and slow temperature/model drift must not move the reference. */
    if (fabsf(acceleration) < config->gesture_acceleration_rad_s2 ||
        acceleration * error >= 0.0f) {
        state->gesture_elapsed_s = 0.0f;
        state->gesture_direction = 0;
        return false;
    }
    if (direction != state->gesture_direction) {
        state->gesture_direction = direction;
        state->gesture_start_velocity_rad_s = trend_velocity;
        state->gesture_elapsed_s = 0.0f;
    }
    state->gesture_elapsed_s += dt;
    return state->gesture_elapsed_s >= config->gesture_confirm_s &&
        (trend_velocity - state->gesture_start_velocity_rad_s) * (float)direction >=
            config->gesture_delta_rad_s;
}

static KNOB_IRAM bool clutch_confirmed(FrictionlessHoldState *state,
                             const FrictionlessHoldConfig *config,
                             float nominal, float dt)
{
    if (!state->gesture_ready) {
        state->clutch_elapsed_s = 0.0f;
        state->clutch_trend_elapsed_s = 0.0f;
        state->clutch_trend_direction = 0;
        return false;
    }
    const float error = state->reference_velocity_rad_s - state->capture_velocity_rad_s;
    // This motor's no-touch traces trigger the original clutch at repeatable
    // rotor angles twice per turn. Require a sustained trend away from the
    // reference, not merely a large half-cycle of ripple plus PI correction.
    // 150 ms rejects the away-going quarter-cycle of 3 Hz and faster ripple;
    // the ordinary force/error checks still confirm an actual speed change.
    const int8_t trend_direction = error > 0 ? 1 : -1;
    if (fabsf(error) >= config->clutch_error_rad_s &&
        state->capture_acceleration_rad_s2 * error < 0.0f) {
        if (state->clutch_trend_direction != trend_direction) {
            state->clutch_trend_elapsed_s = 0;
            state->clutch_trend_direction = trend_direction;
        }
        state->clutch_trend_elapsed_s += dt;
    } else {
        state->clutch_trend_elapsed_s = 0;
        state->clutch_trend_direction = 0;
    }
    /* Compare with the learned loss bias, not with zero current: ordinary
       bearing friction may already need a substantial steady correction. */
    const float correction = state->output_current_a - nominal;
    state->filtered_correction_current_a += dt / (config->clutch_current_tau_s + dt) *
        (correction - state->filtered_correction_current_a);
    const float additional = state->filtered_correction_current_a - state->settled_integral_current_a;
    if (fabsf(error) >= config->clutch_error_rad_s &&
        fabsf(additional) >= config->clutch_current_a && additional * error > 0.0f) {
        state->clutch_elapsed_s += dt;
    } else {
        state->clutch_elapsed_s = 0.0f;
        if (fabsf(error) < config->clutch_error_rad_s * 0.25f) {
            state->settled_integral_current_a += dt / (0.5f + dt) *
                (state->integral_current_a - state->settled_integral_current_a);
        }
    }
    return state->clutch_trend_elapsed_s >= .150f &&
        (state->clutch_elapsed_s >= config->clutch_confirm_s ||
        (fabsf(additional) >= config->clutch_fast_current_a &&
         state->clutch_elapsed_s >= config->clutch_fast_confirm_s &&
         state->capture_acceleration_rad_s2 * error < 0.0f));
}

static KNOB_IRAM float update_hold(FrictionlessHoldState *state,
                            const FrictionlessHoldConfig *config,
                            float velocity_rad_s, float feedforward_a,
                            float current_limit_a, float dt_s, bool enabled, float ripple_residual_a);

float frictionless_hold_step(FrictionlessHoldState *state,
                            const FrictionlessHoldConfig *config,
                            float velocity_rad_s, float feedforward_a,
                            float current_limit_a, float dt_s, bool enabled, float ripple_residual_a)
{
    if (state == NULL) {
        return 0.0f;
    }
    if (!config_valid(config) || !isfinite(velocity_rad_s) ||
        !isfinite(feedforward_a) || !isfinite(current_limit_a) || !isfinite(ripple_residual_a) ||
        !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.020f ||
        current_limit_a <= 0.0f) {
        frictionless_hold_reset(state);
        return 0.0f;
    }

    return update_hold(state, config, velocity_rad_s, feedforward_a,
                       current_limit_a, dt_s, enabled, ripple_residual_a);
}

static float update_hold(FrictionlessHoldState *state,
                         const FrictionlessHoldConfig *config,
                         float velocity_rad_s, float feedforward_a,
                         float current_limit_a, float dt_s, bool enabled, float ripple_residual_a)
{
    if (!state->velocity_initialized) {
        state->filtered_velocity_rad_s = velocity_rad_s;
        state->capture_velocity_rad_s = velocity_rad_s;
        state->velocity_initialized = true;
    }
    // Follow the rising edge of a flick, then resist speed ripple during the
    // two averaging windows. The TRACK gesture filters keep their own timing.
    const bool launching = state->phase == FRICTIONLESS_HOLD_ACQUIRE;
    const bool coasting = launching && state->phase_elapsed_s >= .050f;
    const float tau_s = launching ? (coasting ? .075f : .012f) : config->acceleration_tau_s;
    state->acceleration_rad_s2 = (velocity_rad_s - state->filtered_velocity_rad_s) / (tau_s + dt_s);
    state->filtered_velocity_rad_s += dt_s * state->acceleration_rad_s2;
    const float capture_acceleration =
        (state->filtered_velocity_rad_s - state->capture_velocity_rad_s) /
            (config->startup_trend_tau_s + dt_s);
    state->capture_velocity_rad_s += dt_s * capture_acceleration;
    state->capture_acceleration_rad_s2 += dt_s / (config->startup_trend_tau_s + dt_s) *
        (capture_acceleration - state->capture_acceleration_rad_s2);

    if (!enabled) {
        clear_goal(state);
        state->phase = FRICTIONLESS_HOLD_OBSERVE;
        state->direction = 0;
        state->restart_remaining_s = 0.0f;
        state->control_active = false;
        return 0.0f;
    }

    const float speed = fabsf(velocity_rad_s);
    const int8_t direction = velocity_rad_s > 0.0f ? 1 : -1;
    state->restart_remaining_s = std::max(0.0f, state->restart_remaining_s - dt_s);
    if (speed <= config->stop_velocity_rad_s) {
        if (state->direction != 0) {
            state->restart_remaining_s = config->restart_delay_s;
        }
        clear_goal(state);
        state->phase = FRICTIONLESS_HOLD_REST;
        state->direction = 0;
        state->control_active = true;
        /* A subsequent flick starts a fresh acceleration estimate. */
        state->filtered_velocity_rad_s = velocity_rad_s;
        state->acceleration_rad_s2 = 0.0f;
        state->capture_velocity_rad_s = velocity_rad_s;
        state->capture_acceleration_rad_s2 = 0.0f;
        return 0.0f;
    }

    if (state->direction != 0 && state->direction != direction) {
        clear_goal(state);
        state->phase = FRICTIONLESS_HOLD_REST;
        state->direction = 0;
        state->restart_remaining_s = config->restart_delay_s;
        state->filtered_velocity_rad_s = velocity_rad_s;
        state->acceleration_rad_s2 = 0.0f;
        state->capture_velocity_rad_s = velocity_rad_s;
        state->capture_acceleration_rad_s2 = 0.0f;
    }
    if (!state->control_active || state->phase == FRICTIONLESS_HOLD_REST ||
        state->phase == FRICTIONLESS_HOLD_OBSERVE) {
        const bool from_rest = state->phase != FRICTIONLESS_HOLD_OBSERVE;
        state->control_active = true;
        if (speed < config->start_velocity_rad_s || state->restart_remaining_s > 0.0f) {
            return 0.0f;
        }
        if (from_rest) {
            clear_goal(state);
            state->phase = FRICTIONLESS_HOLD_ACQUIRE;
            state->direction = direction;
        } else if (config->max_hold_speed > 0 &&
                   fabsf(state->capture_velocity_rad_s) > config->max_hold_speed) {
            clear_goal(state);
            state->phase = FRICTIONLESS_HOLD_ACQUIRE;
            state->direction = direction;
        } else {
            capture(state, state->capture_velocity_rad_s);
            state->feedback_weight = 1;  // Diagnostic speed drive hands over directly.
        }
    }

    const float nominal = (float)direction * clampf(
        (float)direction * feedforward_a, 0.0f, current_limit_a);
    const float extra = std::min(config->extra_current_limit_a, current_limit_a);
    const float lower = direction > 0 ? -extra : -std::min(-nominal + extra, current_limit_a);
    const float upper = direction > 0 ? std::min(nominal + extra, current_limit_a) : extra;

    if (state->recovery_s > 0) {
        state->recovery_s = std::max(0.f, state->recovery_s - dt_s);
    } else if (state->phase == FRICTIONLESS_HOLD_TRACK && !config->freeze) {
        state->phase_elapsed_s += dt_s;
        const bool fast_gesture = gesture_confirmed(state, config, dt_s);
        const bool slow_gesture = clutch_confirmed(state, config, nominal, dt_s);
        // A short departure softens the servo immediately. Do not move the
        // goal on that evidence alone: even a 3 Hz ripple has a 167 ms lobe.
        const bool fast = config->max_hold_speed > 0 && fabsf(state->reference_velocity_rad_s) >= 15.f;
        // Reject tooth ripple in the gesture path without slowing the PI.
        const float deviation = state->reference_velocity_rad_s - velocity_rad_s;
        state->touch_error += dt_s / (.008f + dt_s) * (deviation - state->touch_error);
        const float error = fast ? state->touch_error : deviation;
        // A clipped crest of the angle table can require more than 15 mA
        // of PI effort at 2 rad/s with no finger present. Ignore this part
        // when classifying a touch, including while the gain is reduced.
        const float effort = config->kp_a_per_rad_s * error + state->integral_current_a -
            state->settled_integral_current_a - ripple_residual_a;
        // Use lighter thresholds only where the calibrated map has reduced
        // ripple. Keep enough feedback to climb a tooth near walking speed.
        const bool light = config->unload_limit >= .4f && fabsf(state->reference_velocity_rad_s) >= 3.f;
        if (fabsf(error) > (fast ? .78f : light ? .4f : .65f) && effort * error > 0 &&
            fabsf(effort) > (light ? .5f : 1.f) * config->clutch_current_a) {
            if (state->away_s * error < 0) state->away_s = 0;
            state->away_s += copysignf(dt_s, error);
        } else if (fabsf(error) < (fast ? .52f : light ? .14f : .45f) || (!light && effort * error <= 0) ||
                   state->away_s * error < 0) {
            state->away_s = 0;
        }
        // Above the map's useful range a few mA of unlearned loss can
        // itself produce a lasting speed error. Keep the PI in authority
        // until the real speed has settled before interpreting it as touch.
        // A filtered departure over 1 rad/s is stronger evidence than a
        // grazing tooth. After confirmation, halve the proportional term
        // in 4 ms without changing the frozen goal on this evidence alone.
        const bool clear_touch = fast && fabsf(error) > 1.f;
        const float confirm = clear_touch ? .005f : light ? .008f : .010f;
        const bool backing_off = fabsf(state->away_s) >= confirm &&
            (fast ? state->gesture_ready : fabsf(nominal) < .040f);
        const float unload_rate = clear_touch ? 125.f : 65.f;
        state->unload = clampf(state->unload + (backing_off ? unload_rate : -100.f) * dt_s,
                               0, config->unload_limit);
        const bool changed = new_plateau(state, error, dt_s);
        const float goal = state->reference_velocity_rad_s - state->previous_mean;
        if (changed && backing_off && goal * direction >= 1.25f &&
            (config->max_hold_speed == 0 || fabsf(goal) <= config->max_hold_speed)) {
            capture(state, goal, clampf(state->settled_integral_current_a, lower - nominal, upper - nominal));
        } else if (fast_gesture || slow_gesture ||
            (state->gesture_ready && fabsf(state->away_s) >= .175f && backing_off)) {
            const float learned_bias = state->settled_integral_current_a;
            clear_goal(state);
            state->phase = FRICTIONLESS_HOLD_YIELD;
            state->yield_bias_current_a = learned_bias;
        }
    }

    if (state->phase == FRICTIONLESS_HOLD_ACQUIRE || state->phase == FRICTIONLESS_HOLD_YIELD) {
        // Average measured speed in two adjacent windows. The old 80 ms
        // cascaded filters intentionally reject ripple for gestures, but
        // lag too far behind a short flick to estimate its release speed.
        // A long rising stroke must not latch its midpoint. Change window
        // length only once per launch; discard a partial low-speed block.
        if (!state->fast_windows && config->max_hold_speed > 0 && speed >= 15.f) {
            state->fast_windows = true;
            state->launch_trend = velocity_rad_s;
            state->window_angle = state->window_s = state->previous_mean = 0;
        }
        if (state->fast_windows) {
            // A long acceleration can leave the 75 ms ripple filter tens
            // of rad/s behind. Bound its lag against a short measured trend
            // so an abruptly released flick is not braked down to that old
            // speed while the two acquisition windows finish.
            state->launch_trend += dt_s / (.003f + dt_s) * (velocity_rad_s - state->launch_trend);
            state->filtered_velocity_rad_s = clampf(state->filtered_velocity_rad_s,
                state->launch_trend - 1.3f, state->launch_trend + 1.3f);
        }
        state->window_angle += velocity_rad_s * dt_s;
        state->window_s += dt_s;
        state->phase_elapsed_s += dt_s;
        const float bias = state->yield_bias_current_a;
        // A slow launch may need all three windows after the 90 ms
        // recoil guard. Keep the full acquisition inside 300 ms.
        const bool slow_window = fabsf(state->window_angle) < 3.f * state->window_s;
        if (state->window_s >= (state->fast_windows ? .020f : slow_window ? .060f : .070f)) {
            const float mean = state->window_angle / state->window_s;
            const float previous = state->previous_mean;
            state->window_s = state->window_angle = 0;
            state->previous_mean = mean;
            const float tolerance = state->fast_windows ? .35f : std::max(.30f, .04f * fabsf(mean));
            const bool settled = fabsf(mean - previous) <= tolerance;
            // Near 2 rad/s the first window can still include breakaway.
            // Average the second and third windows there.
            const bool fallback = !state->fast_windows && state->phase_elapsed_s >= .17f &&
                (config->max_hold_speed == 0 || slow_window || (mean - previous) * direction < tolerance);
            const float goal = .5f * (previous + mean);
            // A fractional count at the upper boundary may straddle W.
            // Never treat a sustained out-of-band speed as a new setpoint.
            if (previous * direction > 0 && mean * direction >= 1.25f &&
                ((settled && !slow_window) || fallback) &&
                (config->max_hold_speed == 0 || fabsf(goal) <= config->max_hold_speed + .15f)) {
                const float target = config->max_hold_speed > 0 ?
                    clampf(goal, -config->max_hold_speed, config->max_hold_speed) : goal;
                if (state->fast_windows) {
                    // The two settled windows supersede the transient launch
                    // trend. Do not count the old rising edge as a gesture.
                    state->filtered_velocity_rad_s = state->capture_velocity_rad_s = target;
                    state->capture_acceleration_rad_s2 = 0;
                }
                capture(state, target, clampf(bias, lower - nominal, upper - nominal));
            }
        }
        if (state->phase != FRICTIONLESS_HOLD_TRACK) {
            // Dampen the fast ripple without pulling back to an old speed.
            const float ripple = std::min(coasting ? .016f : .010f, config->kp_a_per_rad_s) *
                (state->filtered_velocity_rad_s - velocity_rad_s);
            const float limit = coasting ? .018f : .012f;
            state->output_current_a = clampf(nominal + bias + clampf(ripple, -limit, limit), lower, upper);
            state->correction_current_a = state->output_current_a - nominal;
            return state->output_current_a;
        }
    }

    state->feedback_weight = std::min(1.f, state->feedback_weight + 50.f * dt_s);
    const float error = state->reference_velocity_rad_s - velocity_rad_s;
    const float gain = state->feedback_weight * (1.f - state->unload);
    const float proportional = config->kp_a_per_rad_s * error * gain;
    /* The correction can cancel ALL nominal loss current, even when an old
       saved setting requests excessive feedforward. A symmetric correction
       cap would leave a runaway above that modeling error. */
    state->integral_current_a = clampf(state->integral_current_a,
                                      lower - nominal, upper - nominal);
    const float unconstrained = nominal + proportional + state->integral_current_a;
    const float delta = state->unload > 0 || config->freeze ? 0 :
        config->ki_a_per_rad * error * dt_s * state->feedback_weight;
    if ((unconstrained < upper || delta < 0.0f) &&
        (unconstrained > lower || delta > 0.0f)) {
        state->integral_current_a = clampf(state->integral_current_a + delta,
                                          lower - nominal, upper - nominal);
    }
    state->output_current_a = clampf(nominal + proportional + state->integral_current_a,
                                    lower, upper);
    state->correction_current_a = state->output_current_a - nominal;
    return state->output_current_a;
}

} // namespace frictionless_detail
const char* validate_frictionless(const FrictionlessConfig& c) {
    for (const float value : {c.friction, c.viscous, c.scale, c.hold_kp, c.hold_ki})
        if (!std::isfinite(value)) return "frictionless_non_finite";
    if (c.friction < 0 || c.friction > .8f) return "frictionless_friction_range";
    if (c.viscous < 0 || c.viscous > .02f) return "frictionless_viscous_range";
    if (c.scale < 0 || c.scale > 10) return "frictionless_scale_range";
    if (c.hold_kp < 0 || c.hold_kp > 1 || c.hold_ki < 0 || c.hold_ki > 5)
        return "frictionless_pi_range";
    return nullptr;
}
void Frictionless::reset() { *this = {}; }
void Frictionless::missed_feedback() {
    if (hold_.phase != frictionless_detail::FRICTIONLESS_HOLD_TRACK) return;
    // Keep the frozen goal. A transient loss of drive can create a large
    // velocity error as the current loop recovers. Require fresh evidence.
    hold_.recovery_s = .060f;
    hold_.unload = hold_.away_s = 0;
    hold_.gesture_elapsed_s = hold_.clutch_elapsed_s = hold_.clutch_trend_elapsed_s = 0;
    hold_.gesture_direction = hold_.clutch_trend_direction = 0;
}
void Frictionless::observe_angle(float wrapped, uint32_t timestamp_us, float angle_current) {
    if (!std::isfinite(wrapped) || !std::isfinite(angle_current)) { reset(); return; }
    auto& m = motion_;
    const uint32_t elapsed = timestamp_us - m.begin_us;
    if (!m.observed || elapsed > 6000) {
        m = {timestamp_us, wrapped, 0, 0, true, angle_current, angle_current};
        return;
    }
    m.last_load = angle_current;
    if (elapsed < 4000) return;
    // MT6701: two concordant 4 ms intervals, >=3 counts in total.
    // During hold, reject even a final one-code toggle at a stop.
    float delta = wrapped - m.origin;
    if (delta > pi) delta -= tau;
    if (delta < -pi) delta += tau;
    constexpr float count = tau / 16384.f;
    const bool downhill = !armed_ && delta * m.start_load < 0 && std::abs(m.start_load) > recoil_threshold;
    const bool gentle = hold_.phase == frictionless_detail::FRICTIONLESS_HOLD_REST &&
        !downhill && !opposing_only();
    const float threshold = (gentle ? .5f : 1.5f) * count;
    if (std::abs(delta) < threshold || delta * m.direction < 0) {
        m.direction = 0;
        m.start_load = angle_current;
    }
    if (delta * m.previous_delta > 0 &&
        std::abs(delta + m.previous_delta) > (gentle ? 2.5f : 4.5f) * count &&
        std::abs(delta) >= threshold) m.direction = delta > 0 ? 1 : -1;
    m.begin_us = timestamp_us;
    m.origin = wrapped;
    m.previous_delta = delta;
}

float Frictionless::step(const FrictionlessConfig& c, float velocity, float dt,
                        float current_limit, bool drive_override, float map_weight, float ripple_residual,
                        const FlywheelLimits* limits) {
    using namespace frictionless_detail;
    if (validate_frictionless(c) || !std::isfinite(velocity) ||
        !std::isfinite(dt) || dt <= 0 || dt > .002f ||
        !std::isfinite(current_limit) || current_limit < 0 ||
        current_limit > max_motor_current || !(map_weight >= 0 && map_weight <= 1) ||
        !std::isfinite(ripple_residual) || (limits && !(limits->max_hold_speed >= 0 &&
        limits->max_hold_speed <= FlywheelEnvelope::maximum_speed))) {
        reset(); return 0;
    }
    if (limits && (limits->coasting || limits->max_hold_speed == 0)) {
        // Keep measuring real displacement while paused. Neither the old
        // PI state nor the pre-pause velocity may seed the next capture.
        if (initialized_) {
            const auto motion = motion_;
            reset();
            motion_ = motion;
        }
        return 0;
    }
    const float budget = std::min(current_limit, .8f);
    if (!initialized_) { velocity_ = velocity; initialized_ = true; }
    // With a separate displacement gate the feedback can react early enough
    // to cross a cogging peak, without using a noisy speed as proof of motion.
    else {
        // Keep the proven slow-speed filter. As the map retires the
        // 12/14-per-turn torque ripple moves through the speed loop's
        // bandwidth. Above 16 rad/s use AngleTracker's 0.5 ms velocity
        // directly. Another pole here reinforces both lobes at 40 rad/s.
        const float blend = limits ? std::clamp((std::abs(velocity_) - 12.f) / 4.f, 0.f, 1.f) : 0;
        const float tau_s = motion_.observed ? .0045f * (1.f - blend) : .008f;
        velocity_ += dt / (tau_s + dt) * (velocity - velocity_);
    }
    // Prevent finite but physically impossible velocities from overflowing
    // the acceleration/model arithmetic, without inventing a speed target.
    if (!std::isfinite(velocity_) || std::abs(velocity_) > 10000.0f) {
        reset(); return 0;
    }
    zero_budget_s_ = budget == 0 ? std::min(.02f, zero_budget_s_ + dt) : 0;
    restart_s_ = std::max(0.0f, restart_s_ - dt);
    const float speed = std::abs(velocity_);
    const int direction = velocity_ > 0 ? 1 : -1;
    const bool physical_stop = motion_.observed && motion_.direction != direction;
    const bool starting = motion_.observed && hold_.phase == FRICTIONLESS_HOLD_REST;
    const bool downhill = !armed_ && motion_.start_load * direction < -recoil_threshold;
    const float stopped = starting && !downhill && !opposing_only() ? .065f : .2f;
    if (c.scale == 0 || speed <= stopped || physical_stop) {
        if (direction_ != 0) {
            restart_s_ = .04f;
            // The speed gate can close before a 4 ms displacement interval
            // finishes. Remember the tooth at the stop, not the last launch.
            motion_.start_load = motion_.last_load;
        }
        frictionless_hold_reset(&hold_);
        direction_ = 0; armed_ = false; arm_s_ = feedforward_ = launch_velocity_ = 0;
        return 0;
    }
    if (direction != direction_) {
        if (direction_ != 0) restart_s_ = .04f;
        frictionless_hold_reset(&hold_);
        direction_ = direction; armed_ = false; arm_s_ = feedforward_ = launch_velocity_ = 0;
    }
    // A tooth can briefly accelerate a slow turn past 1.25 rad/s.
    // Require the slower estimate to cross as well before applying full loss.
    launch_velocity_ += dt / (.035f + dt) * (velocity_ - launch_velocity_);
    if (budget == 0) {
        // The measured-current limiter may briefly reserve all capacity for
        // d-axis feedback. This is valid feedback with zero torque capacity,
        // not a sensor discontinuity or a new hand release. Keep observing
        // stop/reversal above, but do not integrate or recapture a goal here.
        hold_.output_current_a = hold_.correction_current_a = 0;
        if (zero_budget_s_ >= .02f - 1e-7f) {
            frictionless_hold_reset(&hold_);
            armed_ = false; arm_s_ = feedforward_ = launch_velocity_ = 0;
        }
        return 0;
    }
    if (!armed_) {
        arm_s_ = speed >= .6f ? arm_s_ + dt : 0;
        if (restart_s_ > 0 || (!motion_.observed && arm_s_ < .005f)) return 0;
        armed_ = true;
        // Release at a cogging peak can look like a flick. When the initial
        // motion follows the measured passive torque, allow the map only to
        // oppose it until there is evidence of sustained hand motion.
        recoil_s_ = downhill && !(limits && speed >= 15.f) ? .090f : 0;
    }
    if (recoil_s_ > 0 && !drive_override) {
        recoil_s_ = std::max(0.f, recoil_s_ - dt);
        return 0;
    }
    recoil_s_ = 0;
    if (!drive_override && motion_.observed &&
        ((starting && (speed < 1.25f || direction * launch_velocity_ < 1.25f)) ||
         (hold_.phase == FRICTIONLESS_HOLD_ACQUIRE && direction * launch_velocity_ < .94f))) {
        // A positive slope in the old 0.2..0.6 rad/s loss model made the
        // motor alternate between sticking and surging. Ramp a small current
        // with time instead. A downhill tooth can supply this effort itself.
        if (hold_.phase == FRICTIONLESS_HOLD_ACQUIRE) frictionless_hold_reset(&hold_);
        const float cap = std::min(budget, .008f);
        const float loss = std::min(cap, .32f * c.scale * (c.friction + c.viscous * speed));
        feedforward_ = direction * std::min(loss, std::abs(feedforward_) + .20f * dt);
        const float downhill = std::max(0.f, -direction * ripple_residual) * map_weight;
        const float assist = direction * std::max(0.f, std::abs(feedforward_) - downhill);
        const float damping = std::min(.006f, c.hold_kp) * (launch_velocity_ - velocity_);
        // At breakaway, cap damping by the assistance that has ramped in.
        const float damping_limit = std::min(.012f, .8f * std::abs(feedforward_) + downhill);
        const float limit = std::min(.014f, budget);
        const float output = std::clamp(assist + std::clamp(damping, -damping_limit, damping_limit),
                                        -limit, limit);
        hold_.correction_current_a = output - feedforward_;
        return output;
    }
    const float x = std::clamp((speed - .2f) / .4f, 0.0f, 1.0f);
    const float taper = x * x * (3 - 2 * x);
    // Average loss only. No angle coefficients from a different motor/zero.
    // The exponential rounds away in single precision above 12 rad/s.
    const float low_speed = speed >= 12 ? 1.f : 1 + .30f * std::exp(-speed * speed / 9.0f);
    // The unloaded 22008 needs about 16 mA to sustain +/-25 rad/s, even
    // after the table has faded. Keep the launch allowance through the
    // acquisition damper, then slew down to the measured running loss.
    const float fast = limits ? std::clamp((speed - 15.f) / 10.f, 0.f, 1.f) : 0;
    const bool running = hold_.phase == FRICTIONLESS_HOLD_TRACK || hold_.phase == FRICTIONLESS_HOLD_YIELD;
    const float loss_factor = .72f - .17f * std::max(map_weight, running ? fast : 0.f);
    const float model = c.scale * taper * loss_factor * (c.friction * low_speed + c.viscous * speed);
    const float nominal_limit = std::min(.06f, budget);
    const float nominal = direction * std::min(model, nominal_limit);
    feedforward_ = std::clamp(feedforward_ + std::clamp(nominal - feedforward_, -dt, dt),
                              -nominal_limit, nominal_limit);
    // Fallback for velocity-only callers without a displacement gate.
    if (!drive_override && hold_.phase == FRICTIONLESS_HOLD_REST && speed < 1.25f)
        return feedforward_;
    auto hold_config = frictionless_hold_default_config();
    hold_config.kp_a_per_rad_s = c.hold_kp;
    hold_config.ki_a_per_rad = c.hold_ki;
    // Give the faster feedback path a little more damping as spatial
    // feedforward retires. Respect zero gain and never boost a high tuning.
    hold_config.kp_a_per_rad_s += fast * std::clamp(.022f - c.hold_kp, 0.f, .375f * c.hold_kp);
    // A finger slowing the wheel must not reduce its own release authority
    // as it moves through the table fade. Use the held speed, not the
    // instantaneous velocity. Keep low-speed tooth rejection unchanged.
    if (!limits || std::abs(hold_.reference_velocity_rad_s) < 15.f)
        hold_config.unload_limit *= map_weight;
    if (limits) {
        hold_config.max_hold_speed = limits->max_hold_speed;
        hold_config.freeze = limits->freeze;
    }
    // Only validated inputs and the fixed gesture constants enter here.
    // The public detail function also accepts custom gesture settings and
    // validates them separately, outside this 5 kHz production path.
    const float result = update_hold(&hold_, &hold_config, velocity_,
        feedforward_, budget, dt, !drive_override, ripple_residual);
    if (!std::isfinite(result)) { reset(); return 0; }
    return std::clamp(result, -budget, budget);
}
} // namespace knob
