#pragma once
#include "control.hpp"
#include "current_observer.hpp"
#include "flywheel.hpp"
#include "cogging.hpp"
#include "frictionless.hpp"
#include "reference_modes.hpp"
#include "bus_voltage.hpp"
#include "calibration_sequence.hpp"
#include "calibration_quality.hpp"
#include "cJSON.h"
#include <array>
#include "sdkconfig.h"
#if CONFIG_KNOB_DIAGNOSTICS
#include "diagnostics.hpp"
#endif
namespace knob {
enum class Op { status, configure, observer, calibrate, calibrate_cogging, cogging_read, enable, disable, clear, zero, pulse, save,
    wheel_enable, wheel_disable, wheel_configure,
    restart_sampling // Internal console request after NVS writes; never decoded from JSON.
#if CONFIG_KNOB_DIAGNOSTICS
    , diagnose, diagnostic_read, diagnostic_hold, diagnostic_restore_calibration, test_begin, test_end
#endif
};
enum class State { idle, offsets, align, sweep, settle, active, fault };
const char* state_name(State state);
struct Request {
    int id = 0; Op op = Op::status; Config config{}; bool renew_lease = true;
    FrictionlessConfig frictionless_config{};
    bool frictionless_update = false;
    CoggingConfig cogging_config{};
    bool cogging_update = false;
    unsigned cogging_offset = 0;
    ReferenceModeBank reference_modes{};
    uint16_t reference_update_mask = 0;
    bool reference_defaults = false;
    CalibrationPlan calibration_plan{};
    ObserverMode observer_mode = ObserverMode::raw;
    float wheel_gain = 1;
#if CONFIG_KNOB_DIAGNOSTICS
    DiagnosticPlan diagnostic{};
    Calibration diagnostic_calibration{};
    int diagnostic_offset = 0;
    bool test_command = false;
#endif
};
// The most recent attempt is separate from the last accepted calibration.
// Failed/cancelled attempts cannot overwrite the accepted result or its quality.
static_assert(CalibrationSequence::verification_points == calibration_verification_points);
static_assert(CalibrationSequence::maximum_verification_error == calibration_verification_maximum);
struct CalibrationReport {
    const char* stage = "not_run";
    const char* error = "none";
    bool passed = false, cancelled = false;
    unsigned attempts = 0, point = 0;
    float elapsed_s = 0;
    float zero_forward = 0, zero_reverse = 0;
    float observed_angle = 0, observed_command = 0;
    float mechanical_range = 0;
    std::array<float, CalibrationSequence::verification_points> verification_errors{};
    unsigned verification_samples = 0;
    float observed_d = 0, observed_q = 0, tracking_error = 0, saturation_fraction = 0;
    CalibrationQuality quality{};
    std::array<std::array<float, 3>, 3> phase_response{};
    std::array<std::array<float, 3>, 3> reverse_phase_response{};
};
struct ObserverStatus {
    ObserverMode mode = ObserverMode::raw;
    bool available = false, used = false;
    std::array<uint8_t, 2> phases{};
    CurrentEstimate estimate{};
    uint32_t updates = 0, applied = 0, gaps = 0, mismatches = 0, invalid = 0, single_phase = 0;
    uint32_t downweighted = 0, fallback_limited = 0, recovery_limited = 0;
    uint32_t calls = 0, cycles = 0, max_cycles = 0;
    uint64_t total_cycles = 0;
};
struct Snapshot {
    Config config{};
    ReferenceModeBank reference_modes = default_reference_modes();
    FrictionlessConfig frictionless_config{};
    int frictionless_phase = 0;
    float frictionless_reference = 0, frictionless_correction = 0, frictionless_feedforward = 0;
    float frictionless_feedback_weight = 0, frictionless_map_weight = 0;
    bool frictionless_unloading = false;
    bool flywheel_supported = false;
    FlywheelLimits flywheel{};
    Calibration calibration{};
    CalibrationQuality calibration_quality{};
    CalibrationReport calibration_report{};
    CoggingConfig cogging_config{};
    CoggingQuality cogging_quality{};
    CoggingReport cogging_report{};
    bool cogging_valid = false, cogging_active = false;
    float cogging_current = 0;
    std::array<float, 3> offset_noise_a{}, offset_sem_a{}, offset_drift_a{};
    State state = State::idle;
    State fault_from = State::idle;
    const char* fault = "none";
    const char* hardware_detail = "none";
    int hardware_error = 0;
    int encoder_error = 0, fault_magnet = 0;
    uint32_t encoder_failures = 0, encoder_retries = 0;
    float angle = 0, velocity = 0, velocity_fast = 0, id = 0, iq = 0, target = 0, sub_position = 0;
    float target_d = 0, detent_speed = 0, reversal_speed = 0;
    float detent_strength_limit = max_haptic_strength;
    ObserverStatus observer{};
    std::array<float, 3> currents{}, volts{}, offsets{}, duty{};
    int position = 0, magnet = 0;
    float endstop_released_turns = 0;
    bool current_valid = false;
    bool adc_sample_valid = false, sampling_restart_required = false;
    uint8_t adc_reject_reasons = 0;
    std::array<uint32_t, 6> adc_reject_counts{};
    BusVoltageSample bus_sample{};
    float bus_voltage_used = Config{}.bus_voltage;
    float effective_voltage_limit = 0;
    int bus_voltage_age_us = 0;
    bool bus_voltage_valid = false;
    uint32_t rejected = 0, reused_samples = 0;
    uint32_t missed_samples = 0, control_cycles = 0;
    uint32_t control_stack_free = 0;
    uint32_t timing_skips = 0, sampling_recoveries = 0, pwm_deferred = 0;
    uint32_t adc_timing_skips = 0, encoder_timing_skips = 0;
    float pwm_peak_duty = 0;
    uint32_t pwm_full_duty_cycles = 0;
    float control_hz = 0, control_interval_us = 0, control_max_us = 0;
    int encoder_age_us = 0, encoder_age_max_us = 0;
    std::array<uint32_t, 2> adc_dma_words{};
    std::array<uint32_t, 2> adc_current_words{};
    // Sampling experiment: preserve all pipeline slots and their PWM timing.
    std::array<uint32_t, 3> adc_slot_words{};
    std::array<int16_t, 3> adc_trigger_ticks{}, adc_callback_ticks{};
    std::array<int16_t, 3> adc_done_ticks{};
    std::array<uint32_t, 3> adc_done_words{};
    std::array<uint32_t, 3> adc_armed_words{};
    std::array<uint16_t, 3> adc_done_elapsed_us{};
    uint8_t adc_done_mask = 0, adc_done_down_mask = 0;
    uint8_t adc_done_raw_mask = 0;
    std::array<uint8_t, 3> adc_trigger_sar{}, adc_callback_sar{};
    std::array<uint16_t, 3> adc_callback_elapsed_us{};
    std::array<uint16_t, 3> adc_trigger_elapsed_us{};
    std::array<std::array<uint16_t, 3>, 3> adc_pwm_compare_before{}, adc_pwm_compare_after{};
    uint16_t phase_skew_us = 0;
    uint8_t adc_completed_mask = 0, adc_window_after_mask = 0;
    uint8_t adc_slot_mask = 0;
    uint8_t adc_trigger_down_mask = 0, adc_callback_down_mask = 0;
    std::array<uint16_t, 3> pwm_compare_before{}, pwm_compare_after{};
    uint32_t pwm_latch_sequence = 0;
    bool pwm_compare_valid = false;
    float pwm_apply_delay_us = 0;
    float sample_us = 0, loop_us = 0, encoder_us = 0, control_us = 0;
    int fault_sample_interval_us = 0, fault_sample_age_us = 0;
    int fault_sample_start_tick = 0, fault_sample_end_tick = 0;
    float fault_sample_us = 0;
    bool fault_sample_valid = false;
    std::array<uint32_t, 2> fault_adc_dma_words{};
    std::array<int, 2> fault_adc_raw{}, fault_adc_phase{};
    bool fault_adc_captured = false;
    float voltage_d = 0, voltage_q = 0;
    bool quiet_output = false;
    float current_target_limit = 0;
    float current_trip_limit = overcurrent_threshold(Config{}.current_limit);
    bool current_limited = false;
    float haptic_scale = 0;
    bool speed_limited = false, haptic_paused = false;
    std::array<float, 3> fault_currents{};
    bool fault_current_valid = false;
    float fault_current_trip_limit = 0;
    float fault_angle = 0, fault_velocity = 0, fault_velocity_fast = 0;
    float fault_detent_speed = 0, fault_reversal_speed = 0, fault_target = 0;
    int sample_start_tick = 0, sample_end_tick = 0;
#if CONFIG_KNOB_DIAGNOSTICS
    DiagnosticSummary diagnostic{};
#endif
};
struct Reply {
    const char* error = nullptr; Snapshot snapshot{}; int request_id = -1;
    bool reference_defaults = false;
    // Only set for cogging_read. Accepted data is immutable until the next
    // console-initiated calibration, and never copied into ordinary snapshots.
    const CoggingTable* cogging_table = nullptr;
    unsigned cogging_offset = 0;
#if CONFIG_KNOB_DIAGNOSTICS
    std::array<DiagnosticSample, 4> diagnostic_samples{};
    int diagnostic_offset = 0, diagnostic_count = 0;
#endif
};
const char* decode_request(const char* line, Request& request);
cJSON* encode_reply(int id, const Reply& reply);
bool load_settings(Snapshot& state, CoggingTable& table);
bool save_settings(const Snapshot& state, const CoggingTable& table);
}
