#include "cogging.hpp"
#include <algorithm>
#include <cmath>

namespace knob {
namespace {
constexpr unsigned mask = cogging_points - 1;
static_assert((cogging_points & mask) == 0);
constexpr float per_rad = cogging_points / tau;
constexpr float minimum_correlation = .90f;
constexpr float maximum_tracking_rms = .015f;
constexpr float minimum_ripple = .001f;
constexpr float verification_ratio = .8f;
// Reach zero requested speed over 250 ms, then release the remaining
// holding force promptly. A long, progressively softer position hold lets
// the passive rotor pull away from the stopped reference before switch-off.
constexpr float ramp_s = .25f, lead_s = .25f, taper_s = .010f;
// A resumed segment already approaches its ramp under closed-loop control.
// Allow another 125 ms at constant speed before accepting data, then cover
// the last 0.10 rad again. Keep both local and total interruption bounds.
constexpr float resume_lead_s = .125f, overlap_rad = .10f;
constexpr unsigned max_turn_resumes = 8, max_resumes = 64;
constexpr unsigned minimum_samples = 6;

int16_t quantize(float current) {
    const float counts = current / cogging_unit;
    return static_cast<int16_t>(counts + (counts >= 0 ? .5f : -.5f));
}
bool verified(const CoggingQuality& q) {
    for (const float c : {q.repeatability, q.speed_correlation})
        if (!(c >= minimum_correlation && c <= 1)) return false;
    if (!(q.tracking_rms >= 0 && q.tracking_rms <= maximum_tracking_rms &&
          q.rms >= minimum_ripple && q.rms <= q.peak && q.peak <= cogging_scan_limit)) return false;
    for (unsigned i = 0; i < 2; ++i)
        if (!(q.speed_rms_off[i] > 0 && q.speed_rms_off[i] < 5 && q.speed_rms_on[i] >= 0 &&
              q.speed_rms_on[i] <= verification_ratio * q.speed_rms_off[i])) return false;
    return true;
}
} // namespace

const char* validate_cogging(const CoggingConfig& c) {
    if (c.mode_mask & ~cogging_all_modes) return "cogging_mode_mask";
    if (!(c.gain >= 0 && c.gain <= 1)) return "cogging_gain_range";
    if (!(c.current_limit >= 0 && c.current_limit <= cogging_scan_limit)) return "cogging_current_limit";
    return nullptr;
}

bool valid_cogging_map(const CoggingTable& table, const CoggingQuality& q) {
    if (!verified(q)) return false;
    float peak = 0, squared = 0;
    int sum = 0;
    for (int v : table.values) {
        const float a = v * cogging_unit;
        peak = std::max(peak, std::abs(a));
        squared += a * a;
        sum += v;
    }
    return std::abs(sum) <= int(cogging_points / 2) &&
           std::abs(peak - q.peak) < 1e-6f &&
           std::abs(std::sqrt(squared / cogging_points) - q.rms) < 1e-6f;
}

float CoggingTable::lookup(float angle) const {
    if (!std::isfinite(angle)) return 0;
    const float phase = wrap(angle) * per_rad;
    if (!(phase >= 0 && phase <= cogging_points)) return 0;
    const unsigned i = static_cast<unsigned>(phase);
    const float a = values[i & mask], b = values[(i + 1) & mask];
    return (a + (phase - i) * (b - a)) * cogging_unit;
}

float CoggingCompensator::step(const CoggingConfig& settings, const CoggingTable& table, Mode mode,
        float angle, float velocity, float dt, float headroom, bool motion_allowed, bool opposing_only) {
    const auto c = settings.for_mode(mode);
    if (!c.enabled || !(settings.current_limit > 0 && settings.current_limit <= cogging_scan_limit &&
                        settings.gain > 0 && settings.gain <= 1) ||
        !std::isfinite(velocity) || !std::isfinite(angle) || !(dt > 0 && dt <= .002f)) {
        reset();
        return 0;
    }
    const float speed = std::abs(velocity);
    if (speed >= detent_assist_cutoff || (!motion_allowed && !c.static_enabled)) {
        reset();
        return 0;
    }
    // A short reversal must not chatter the assist. Require motion before
    // applying a table at startup and retire it smoothly on a sustained stop.
    if (moving_ ? speed < .06f : speed > .12f) {
        confirm_s_ += dt;
        if (confirm_s_ >= (moving_ ? .02f : .004f)) {
            moving_ = !moving_;
            confirm_s_ = 0;
        }
    } else confirm_s_ = 0;
    // Ease into a slow hand turn. Keep the usual response when opposing
    // a possible recoil, or once the user is moving at a normal speed.
    const float fade_rate = mode == Mode::frictionless && moving_ && !opposing_only && speed < 1.f ?
        15.f : 50.f;
    weight_ = std::clamp(weight_ + (c.static_enabled || moving_ ? dt : -dt) * fade_rate, 0.f, 1.f);
    active_ = weight_ > 0 && headroom > 0;
    if (!active_) { effective_weight_ = residual_ = 0; return 0; }
    const float fade = std::clamp((detent_assist_cutoff - speed) /
        (detent_assist_cutoff - detent_assist_fade_start), 0.f, 1.f);
    const float mapped = table.lookup(angle);
    const float current = std::clamp(mapped * c.gain, -c.current_limit, c.current_limit);
    effective_weight_ = std::min(1.f, weight_ * fade * fade * (3 - 2 * fade));
    const float result = opposing_only && current * velocity >= 0 ? 0 :
        std::clamp(current * effective_weight_, -headroom, headroom);
    // Use the uncorrected load to discount ripple in gesture detection
    // and reduce downhill assist. Never add clipped current back.
    residual_ = mapped * effective_weight_ - result;
    return result;
}

void CoggingScan::start(int64_t now, float limit) {
    started_us_ = now;
    report_ = {};
    limit_ = std::min(limit, cogging_scan_limit);
    if (!(limit_ > 0)) { abort(now, "cogging_current_limit"); return; }
    bins_.fill({});
    correlations_.fill({});
    discard_ = retrying_ = resuming_ = false;
    report_.busy = true;
    report_.stage = "offsets";
    mean_ = squared_map_ = 0;
}

void CoggingScan::begin_turn(int64_t now, float angle) {
    turn_us_ = now;
    capture_ = tracking_ = folded_ = false;
    last_full_us_ = now;
    last_full_angle_ = wrap(angle);
    if (resuming_) {
        // Reposition from the actual resting point with zero velocity at
        // both ends. Cubic smoothstep bounds speed to 1 rad/s and acceleration
        // to 8 rad/s^2. The usual ramp and lead-in follow this short return.
        return_delta_ = wrap_signed(origin_ - angle);
        const float distance = std::abs(return_delta_);
        return_s_ = std::max(.20f, std::max(1.5f * distance, std::sqrt(.75f * distance)));
        resuming_ = false;
    } else {
        origin_ = wrap(angle);
        covered_s_ = return_delta_ = return_s_ = 0;
        turn_resumes_ = turn_samples_ = turn_rejects_ = index_ = section_ = 0;
        squared_error_ = squared_speed_ = 0;
        retrying_ = discard_;
        discard_ = turn_folded_ = false;
        turn_min_ = 0;
        if (!retrying_) ++report_.pass;
    }
    const unsigned p = report_.pass - 1;
    const int direction = p < training_passes ? ((p / 3) % 2 ? -1 : 1) : (p % 2 ? -1 : 1);
    report_.target_speed = direction * (p < 6 ? .5f : p < training_passes ? 1.f : .75f);
    report_.stage = return_s_ > 0 ? "reposition" : "ramp";
}

CoggingScan::Command CoggingScan::drive(int64_t now, float angle, float velocity, float fast, float dt) {
    if (!busy() || !report_.pass || now < turn_us_ || !std::isfinite(angle) ||
        !std::isfinite(velocity) || !std::isfinite(fast) || !(dt > 0 && dt <= .002f))
        return {0, true, "cogging_feedback"};
    if (expired(now)) return {0, true, "cogging_timeout"};
    if (std::abs(velocity) >= 4.f) return {0, true, "cogging_speed"};
    if (std::abs(return_delta_) > 1.1f) return {0, true, "cogging_tracking"};
    const float t = (now - turn_us_) * 1e-6f - return_s_;
    const float speed = report_.target_speed;
    const float duration = tau / std::abs(speed);
    const float begin = ramp_s + (covered_s_ > 0 ? resume_lead_s : lead_s);
    const float finish = begin + duration - covered_s_;
    const float brake = finish + .10f;
    const float end = brake + ramp_s;
    capture_ = t >= begin && t < finish;
    const bool verify = report_.pass > training_passes;
    const bool apply = report_.pass > training_passes + 2;
    if (t >= end + taper_s) {
        report_.stage = "evaluate";
        return {0, true};
    }
    // Evaluate an absolute-time trapezoid. Integrating single-precision
    // position increments over a full slow turn would create a speed bias.
    float displacement = speed * (t - .5f * ramp_s), reference_speed = speed;
    if (t < 0) {
        const float u = std::clamp(-t / return_s_, 0.f, 1.f);
        displacement = -return_delta_ * u * u * (3 - 2*u);
        reference_speed = 6 * return_delta_ * u * (1 - u) / return_s_;
    } else if (t < ramp_s) {
        reference_speed = speed * (t / ramp_s);
        displacement = .5f * t * reference_speed;
    } else if (t > brake) {
        const float elapsed = std::min(t - brake, ramp_s);
        const float factor = 1 - elapsed / ramp_s;
        reference_speed = speed * factor;
        displacement = speed * (brake - .5f * ramp_s + .5f * elapsed * (1 + factor));
    }
    if (capture_) {
        report_.stage = verify ? (apply ? "verify_on" : "verify_off") : (speed > 0 ? "forward" : "reverse");
        report_.progress = std::max(report_.progress,
            (report_.pass - 1 + (covered_s_ + t - begin) / duration) / passes);
    } else if (t >= begin) report_.stage = "brake";
    else if (t >= 0) report_.stage = "ramp";
    const float error = wrap_signed(origin_ + displacement - angle);
    if (std::abs(error) > .08f) return {0, true, "cogging_tracking"};
    // Isolated clipped samples cost no angular coverage. A continuous gap
    // of half a bin, 10 ms without full torque, or loss of tracking margin
    // can spoil the turn. Stop early, with the ordinary fault guards intact.
    if (!folded_) {
        last_full_us_ = now;
        last_full_angle_ = angle;
    } else if (now - last_full_us_ >= 10000 ||
               std::abs(wrap_signed(angle - last_full_angle_)) >= .5f * tau / cogging_points ||
               std::abs(error) >= .032f) {
        if (std::abs(error) > .035f) return {0, true, "cogging_tracking"};
        if (capture_ && t - begin >= .4f) {
            // Keep the clean part of the turn. Back up 0.10 rad, more than
            // twice the maximum binning error plus the possible gap. This
            // segment remains in the same turn and has no extra vote in the
            // final map. Do not retry an obstruction or a real tracking fault.
            const float advance = t - begin - overlap_rad / std::abs(speed);
            // Shift the ramp origin once so the first measured angle is
            // unchanged by the shorter lead on all subsequent segments.
            const float shift = covered_s_ > 0 ? 0.f : lead_s - resume_lead_s;
            origin_ = wrap(origin_ + speed * (advance + shift));
            covered_s_ += advance;
            resuming_ = true;
        } else if (t < finish && !turn_resumes_ && !retrying_ && turn_samples_ >= turn_rejects_) {
            // A disturbance in the initial ramp or first partial arc gets
            // just one return to the origin. A mostly clipped arc needs a
            // full retry. The final 5% rejection gate applies to all bins.
            resuming_ = true;
        } else if (t < finish) discard_ = true;
        report_.stage = "evaluate";
        return {0, true};
    }
    // The fast encoder estimate already has a 0.5 ms filter. An additional
    // pole here delayed damping through low-speed reversals on the 22008.
    const float feedback = 2.8f * error + .011f * (reference_speed - fast);
    // Independent verification uses the shipped gain/ceiling, regardless
    // of prior user settings. It never learns from its own applied current.
    const CoggingConfig defaults{};
    const float feed = apply ? std::clamp(defaults.gain * candidate_.lookup(angle),
        -defaults.current_limit, defaults.current_limit) : 0;
    const float request = (feedback + feed) * std::clamp((end + taper_s - t) / taper_s, 0.f, 1.f);
    tracking_ = std::abs(error) <= .035f && std::abs(request) < limit_ - 1e-5f;
    speed_error_ = velocity - speed;
    return {std::clamp(request, -limit_, limit_)};
}

void CoggingScan::observe(float angle, float request, float measured, bool usable, bool folded) {
    folded_ = folded;
    turn_folded_ |= folded;
    if (!capture_) return;
    // Include all speed errors, even if that frame cannot be used for Iq.
    squared_speed_ += speed_error_ * speed_error_;
    if (folded || !usable || !tracking_ || !std::isfinite(angle) || !std::isfinite(request) ||
        !std::isfinite(measured) || std::abs(request) >= limit_) {
        ++turn_rejects_;
        ++report_.rejected;
        return;
    }
    // Nearest bin means values[i] describes i*tau/N, not the leading
    // edge of an interval. The last half-bin belongs to the first point.
    const unsigned i = static_cast<unsigned>(wrap(angle) * per_rad + .5f) & mask;
    auto& bin = bins_[i];
    bin.request += request;
    bin.measured += measured;
    ++bin.samples;
    ++turn_samples_;
    ++report_.samples;
}

void CoggingScan::Correlation::add(float a, float b) {
    x += a; y += b; xx += a*a; yy += b*b; xy += a*b;
}
float CoggingScan::Correlation::value() const {
    const float a = xx - x*x / cogging_points, b = yy - y*y / cogging_points;
    if (a <= 0 || b <= 0) return 0;
    return std::clamp((xy - x*y / cogging_points) / std::sqrt(a*b), -1.f, 1.f);
}
float CoggingScan::bidirectional(unsigned speed, unsigned i) const {
    return sums_[speed].values[i] * (cogging_unit / 6);
}

bool CoggingScan::reduce(int64_t now) {
    // Work in short slices with the bridge OFF. Keep USB cancellation and
    // the independent ADC/encoder service live while finalizing the map.
    constexpr unsigned slice = 4;
    const unsigned p = report_.pass - 1;
    auto& q = report_.quality;
    if (expired(now)) return reject(now, "cogging_timeout");
    if (resuming_) {
        if (turn_resumes_ >= max_turn_resumes || report_.resumes >= max_resumes)
            return reject(now, "cogging_clipped");
        ++turn_resumes_;
        ++report_.resumes;
        report_.stage = "resume";
        report_.target_speed = 0;
        return true;
    }
    if (discard_) {
        if (retrying_ || report_.retries >= 4) return reject(now, "cogging_clipped");
        for (unsigned k = 0; k < slice; ++k) bins_[index_++] = {};
        if (index_ < cogging_points) return false;
        ++report_.retries;
        report_.samples -= turn_samples_;
        report_.discarded += turn_samples_;
        report_.progress = float(p) / passes;
        report_.target_speed = 0;
        report_.stage = "retry";
        return true;
    }
    if (turn_rejects_ * 20 > turn_samples_ + turn_rejects_) return reject(now, "cogging_clipped");
    for (unsigned k = 0; k < slice; ++k) {
        const unsigned i = index_++;
        if (section_ == 0) {
            auto& b = bins_[i];
            if (b.samples < minimum_samples) {
                if (!turn_folded_ || retrying_ || report_.retries >= 4) return reject(now, "cogging_coverage");
                discard_ = true;
                index_ = 0;
                return false;
            }
            if (!turn_min_ || b.samples < turn_min_) turn_min_ = b.samples;
            const float average = b.request / b.samples;
            const float error = average - b.measured / b.samples;
            squared_error_ += error * error;
            // Scratch until all bins and current tracking have passed. A
            // rescan cannot partially add a rejected turn to either sum.
            if (p < training_passes) candidate_.values[i] = quantize(average);
            b = {};
        } else if (section_ == 1) {
            const int16_t c = candidate_.values[i];
            auto& sum = sums_[p / 6].values[i];
            sum = p % 6 == 0 ? c : sum + c;
            if (p % 3 < 2) previous_[p % 3].values[i] = c;
            else {
                const unsigned group = p - 2;
                const float a = previous_[0].values[i], b = previous_[1].values[i];
                correlations_[group].add(a, b);
                correlations_[group + 1].add(b, c);
                correlations_[group + 2].add(c, a);
            }
            if (report_.pass == training_passes) {
                const float slow = bidirectional(0, i), fast = bidirectional(1, i);
                correlations_.back().add(slow, fast);
                mean_ += .5f * (slow + fast) / cogging_points;
            }
        } else {
            // Symmetric circular smoothing, no phase shift at zero or at a
            // reversal. Equal turns, directions and speeds get equal weights.
            const auto combined = [&](unsigned bin) {
                return .5f * (bidirectional(0, bin & mask) + bidirectional(1, bin & mask));
            };
            const float value = .25f * (combined(i-1) + 2*combined(i) + combined(i+1)) - mean_;
            if (!(std::abs(value) <= cogging_scan_limit)) return reject(now, "cogging_peak");
            candidate_.values[i] = quantize(value);
            const float amps = candidate_.values[i] * cogging_unit;
            q.peak = std::max(q.peak, std::abs(amps));
            squared_map_ += amps * amps;
        }
    }
    if (index_ < cogging_points) return false;
    index_ = 0;
    if (section_ == 0) {
        if (!report_.min_bin_samples || turn_min_ < report_.min_bin_samples)
            report_.min_bin_samples = turn_min_;
        q.tracking_rms = std::max(q.tracking_rms, std::sqrt(squared_error_ / cogging_points));
        if (!(q.tracking_rms <= maximum_tracking_rms)) return reject(now, "cogging_current_tracking");
        if (p < training_passes) { ++section_; return false; }
        auto& rms = p >= training_passes + 2 ? q.speed_rms_on : q.speed_rms_off;
        rms[p % 2] = std::sqrt(squared_speed_ / (turn_samples_ + turn_rejects_));
    } else if (section_ == 1 && report_.pass == training_passes) {
        q.repeatability = 1;
        for (unsigned j = 0; j < 12; ++j)
            q.repeatability = std::min(q.repeatability, correlations_[j].value());
        q.speed_correlation = correlations_.back().value();
        if (q.repeatability < minimum_correlation) return reject(now, "cogging_repeatability");
        if (q.speed_correlation < minimum_correlation) return reject(now, "cogging_speed_correlation");
        ++section_;
        return false;
    } else if (section_ == 2) {
        q.rms = std::sqrt(squared_map_ / cogging_points);
        if (q.rms < minimum_ripple) return reject(now, "cogging_signal");
    }
    report_.progress = float(report_.pass) / passes;
    report_.target_speed = 0;
    if (report_.pass < passes) {
        report_.stage = "settle";
        return true;
    }
    if (!verified(q)) return reject(now, "cogging_verification");
    report_.busy = false;
    report_.passed = true;
    report_.stage = "complete";
    report_.elapsed_s = (now - started_us_) * 1e-6f;
    return true;
}

bool CoggingScan::reject(int64_t now, const char* error) {
    abort(now, error);
    return true;
}
void CoggingScan::abort(int64_t now, const char* error) {
    report_.busy = report_.passed = false;
    report_.cancelled = !error;
    report_.error = error ? error : "cogging_cancelled";
    report_.stage = error ? "failed" : "cancelled";
    report_.elapsed_s = (now - started_us_) * 1e-6f;
}
CoggingReport CoggingScan::report(int64_t now) const {
    auto result = report_;
    if (busy()) result.elapsed_s = (now - started_us_) * 1e-6f;
    return result;
}
} // namespace knob
