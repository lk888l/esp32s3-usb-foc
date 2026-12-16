#pragma once
#include "control.hpp"
#include <array>
#include <cstdint>

namespace knob {
constexpr unsigned cogging_points = 512;
constexpr float cogging_unit = .0001f; // A per count, positive in encoder coordinates
constexpr float cogging_scan_limit = .10f;
constexpr uint32_t cogging_all_modes = (1u << mode_count) - 1;

struct CoggingConfig {
    bool enabled = false, static_enabled = false;
    uint32_t mode_mask = cogging_all_modes;
    float gain = .5f, current_limit = .030f;
    bool operator==(const CoggingConfig&) const = default;
    // Live edits to a disabled map or to a different mode must not cancel
    // a click, restart a torque transition or reset current feedback.
    CoggingConfig for_mode(Mode mode) const {
        const unsigned index = static_cast<unsigned>(mode);
        if (!enabled || index >= mode_count || !(mode_mask & (1u << index)) ||
            gain == 0 || current_limit == 0) return {};
        // The flywheel must release at rest even if a detent needs static
        // cancellation. A lower user limit and either off switch still win.
        if (mode == Mode::frictionless)
            return {true, false, 1u << index, .8f, current_limit < .030f ? current_limit : .030f};
        return {true, static_enabled, 1u << index, gain, current_limit};
    }
};
const char* validate_cogging(const CoggingConfig& config);

struct CoggingTable {
    std::array<int16_t, cogging_points> values{};
    KNOB_IRAM float lookup(float mechanical_angle) const;
};

struct CoggingQuality {
    float repeatability = 0, speed_correlation = 0, tracking_rms = 0;
    float peak = 0, rms = 0;
    std::array<float, 2> speed_rms_off{}, speed_rms_on{}; // forward, reverse
};
bool valid_cogging_map(const CoggingTable& table, const CoggingQuality& quality);

// One shared map, indexed exclusively by absolute mechanical angle. The
// return value is an additive request BEFORE transition and speed scaling.
class CoggingCompensator {
public:
    void reset() { *this = {}; }
    bool active() const { return active_; }
    float weight() const { return effective_weight_; }
    float residual() const { return residual_; }
    KNOB_IRAM float step(const CoggingConfig& config, const CoggingTable& table, Mode mode,
                         float angle, float velocity, float dt, float headroom,
                         bool motion_allowed = true, bool opposing_only = false);
private:
    bool moving_ = false, active_ = false;
    float confirm_s_ = 0, weight_ = 0, effective_weight_ = 0, residual_ = 0;
};

struct CoggingReport {
    const char* stage = "not_run";
    const char* error = "none";
    bool busy = false, passed = false, cancelled = false;
    unsigned pass = 0, retries = 0, resumes = 0;
    unsigned samples = 0, rejected = 0, discarded = 0, min_bin_samples = 0;
    float elapsed_s = 0, target_speed = 0, progress = 0;
    CoggingQuality quality{};
};

// Acquisition is one bounded pass at a time. Each pass includes a lead-in,
// one full measured turn and a stop. The caller removes drive before reduce().
// The workspace belongs to the motor, never to its stack or a USB snapshot.
class CoggingScan {
public:
    static constexpr unsigned training_passes = 12, passes = training_passes + 4;
    static constexpr int64_t timeout_us = 300000000;
    struct Command {
        float current = 0;
        bool stop = false;
        const char* error = nullptr;
    };
    void start(int64_t now, float limit);
    KNOB_IRAM void begin_turn(int64_t now, float angle);
    KNOB_IRAM Command drive(int64_t now, float angle, float velocity, float fast_velocity, float dt);
    KNOB_IRAM void observe(float angle, float request, float measured, bool usable, bool folded = false);
    // Called only with the bridge off. Returns true once this turn has
    // finished processing (including a possible quality rejection).
    KNOB_IRAM bool reduce(int64_t now);
    void abort(int64_t now, const char* error);
    bool expired(int64_t now) const { return now - started_us_ >= timeout_us; }
    bool busy() const { return report_.busy; }
    float limit() const { return limit_; }
    const CoggingTable& candidate() const { return candidate_; }
    CoggingReport report(int64_t now) const;
private:
    struct Bin { float request = 0, measured = 0; unsigned samples = 0; };
    struct Correlation {
        float x = 0, y = 0, xx = 0, yy = 0, xy = 0;
        KNOB_IRAM void add(float a, float b);
        KNOB_IRAM float value() const;
    };
    std::array<Bin, cogging_points> bins_{};
    // Only two earlier turns are needed for the three correlations in a
    // group. Each speed sum fits in int16_t (six turns of at most 1000).
    std::array<CoggingTable, 2> previous_{}, sums_{};
    CoggingTable candidate_{};
    CoggingReport report_{};
    int64_t started_us_ = 0, turn_us_ = 0, last_full_us_ = 0;
    float limit_ = 0, origin_ = 0, speed_error_ = 0;
    float squared_error_ = 0, squared_speed_ = 0, mean_ = 0, squared_map_ = 0;
    unsigned turn_samples_ = 0, turn_rejects_ = 0, index_ = 0, section_ = 0, turn_min_ = 0;
    float last_full_angle_ = 0;
    // After a bounded interruption the next segment joins the same angular
    // trajectory. Only observations made at the specified speed enter bins.
    float covered_s_ = 0, return_s_ = 0, return_delta_ = 0;
    unsigned turn_resumes_ = 0;
    bool resuming_ = false;
    bool folded_ = false, turn_folded_ = false;
    bool capture_ = false, tracking_ = false, discard_ = false, retrying_ = false;
    std::array<Correlation, 13> correlations_{}; // 4 groups x 3 pairs + cross-speed
    KNOB_IRAM float bidirectional(unsigned speed, unsigned index) const;
    bool reject(int64_t now, const char* error);
};
} // namespace knob
