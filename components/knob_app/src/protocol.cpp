#include "protocol.hpp"
#include "board.hpp"
#include "encoder_config.hpp"
#include "settings_identity.hpp"
#include "cogging_settings.hpp"
#include "cogging_json.hpp"
#include "reference_modes.hpp"
#include "reference_json.hpp"
#include "usb_device.hpp"
#include "wheel_tracker.hpp"
#include "nvs.h"
#include "esp_crc.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cmath>
#include <cstring>
#include <cstddef>
#include <algorithm>
namespace knob {
const char* state_name(State s) {
    constexpr const char* names[] = {"idle", "offsets", "align", "sweep", "settle", "active", "fault"};
    return names[static_cast<int>(s)];
}
namespace {
struct Field { const char* name; float Config::*member; };
constexpr Field fields[] = {{"bus_voltage", &Config::bus_voltage}, {"sense_gain", &Config::sense_gain},
    {"current_limit", &Config::current_limit},
    {"current_kp", &Config::current_kp}, {"current_ki", &Config::current_ki}, {"width", &Config::width},
    {"strength", &Config::strength}, {"endstop", &Config::endstop}, {"damping", &Config::damping}, {"snap", &Config::snap}};
struct FrictionlessField { const char* name; float FrictionlessConfig::*member; };
constexpr FrictionlessField frictionless_fields[] = {
    {"friction", &FrictionlessConfig::friction}, {"viscous", &FrictionlessConfig::viscous},
    {"scale", &FrictionlessConfig::scale}, {"hold_kp", &FrictionlessConfig::hold_kp},
    {"hold_ki", &FrictionlessConfig::hold_ki}};
void array(cJSON* obj, const char* name, const std::array<float, 3>& values) {
    cJSON_AddItemToObject(obj, name, cJSON_CreateFloatArray(values.data(), values.size()));
}
template <typename T, size_t N>
void numeric_array(cJSON* obj, const char* name, const std::array<T, N>& values) {
    std::array<double, N> numbers{};
    for (size_t i = 0; i < N; ++i) numbers[i] = values[i];
    cJSON_AddItemToObject(obj, name, cJSON_CreateDoubleArray(numbers.data(), N));
}
struct Stored { uint32_t version; Config config; Calibration calibration; uint32_t crc; };
struct StoredQuality { SavedCalibrationQuality record; uint32_t crc; };
// Separate record leaves the original 56-byte Config and calibration intact.
struct StoredFrictionless { uint32_t version; FrictionlessConfig config; uint32_t crc; };
struct StoredReferenceModesV1 { uint32_t version; ReferenceModeBankV1 modes; uint32_t crc; };
struct StoredReferenceModes { uint32_t version; ReferenceModeBank modes; uint32_t crc; };
bool valid_reference_modes(const ReferenceModeBank& modes) {
    for (int i = 0; i < reference_config_count; ++i)
        if (validate_reference_config(modes[i], i)) return false;
    return true;
}
void quality_fields(cJSON* object, const CalibrationQuality& q) {
    cJSON_AddNumberToObject(object, "current", q.current);
    cJSON_AddNumberToObject(object, "voltage_limit", q.voltage_limit);
    cJSON_AddNumberToObject(object, "forward_points", q.forward_points);
    cJSON_AddNumberToObject(object, "reverse_points", q.reverse_points);
    cJSON_AddNumberToObject(object, "verification_points", q.verification_points);
    cJSON_AddNumberToObject(object, "pole_pairs", q.measured_pole_pairs);
    cJSON_AddNumberToObject(object, "forward_pole_pairs", q.forward_pole_pairs);
    cJSON_AddNumberToObject(object, "reverse_pole_pairs", q.reverse_pole_pairs);
    cJSON_AddNumberToObject(object, "direction_difference", q.direction_difference);
    cJSON_AddNumberToObject(object, "hysteresis_max", q.hysteresis_max);
    cJSON_AddNumberToObject(object, "residual_rms", q.residual_rms);
    cJSON_AddNumberToObject(object, "residual_max", q.residual_max);
    cJSON_AddNumberToObject(object, "verification_max", q.verification_max);
    cJSON_AddBoolToObject(object, "phase_check_passed", q.phase_check_passed);
    array(object, "offset_noise_a", q.noise_a);
    array(object, "offset_sem_a", q.sem_a);
    array(object, "offset_drift_a", q.drift_a);
}
}
const char* decode_request(const char* line, Request& r) {
    const char* end = nullptr;
    cJSON* root = cJSON_ParseWithOpts(line, &end, true);
    if (!root) return "invalid_json";
    const auto fail = [&](const char* reason) { cJSON_Delete(root); return reason; };
    if (!cJSON_IsObject(root)) return fail("object_required");
    const auto* id = cJSON_GetObjectItemCaseSensitive(root, "id");
    if (!cJSON_IsNumber(id) || !std::isfinite(id->valuedouble) || id->valuedouble < 0 || id->valuedouble > 2147483647 || std::floor(id->valuedouble) != id->valuedouble) return fail("invalid_id");
    r.id = id->valueint;
    const auto* op = cJSON_GetObjectItemCaseSensitive(root, "op");
    if (!cJSON_IsString(op)) return fail("invalid_op");
    struct NamedOp { const char* name; Op op; };
    constexpr NamedOp names[] = {{"status", Op::status}, {"configure", Op::configure}, {"calibrate", Op::calibrate},
        {"calibrate_cogging", Op::calibrate_cogging}, {"cogging_read", Op::cogging_read},
        {"observer", Op::observer},
        {"enable", Op::enable}, {"disable", Op::disable}, {"clear", Op::clear}, {"zero", Op::zero}, {"pulse", Op::pulse}, {"save", Op::save},
        {"wheel_enable", Op::wheel_enable}, {"wheel_disable", Op::wheel_disable},
        {"wheel_configure", Op::wheel_configure}
#if CONFIG_KNOB_DIAGNOSTICS
        , {"diagnose", Op::diagnose}, {"diagnostic_read", Op::diagnostic_read}, {"diagnostic_hold", Op::diagnostic_hold},
        {"diagnostic_restore_calibration", Op::diagnostic_restore_calibration}
#endif
    };
    bool found = false;
    for (auto n : names) if (!std::strcmp(op->valuestring, n.name)) { r.op = n.op; found = true; }
    if (!found) return fail("unknown_op");
    if (r.op == Op::cogging_read) {
        const auto* offset = cJSON_GetObjectItemCaseSensitive(root, "offset");
        if (!cJSON_IsNumber(offset) || !(offset->valuedouble >= 0 && offset->valuedouble < cogging_points) ||
            offset->valueint != offset->valuedouble) return fail("cogging_offset");
        r.cogging_offset = offset->valueint;
    }
    if (r.op == Op::observer) {
        const auto* mode = cJSON_GetObjectItemCaseSensitive(root, "mode");
        if (!cJSON_IsString(mode)) return fail("observer_mode");
        if (!std::strcmp(mode->valuestring, "raw")) r.observer_mode = ObserverMode::raw;
        else if (!std::strcmp(mode->valuestring, "shadow")) r.observer_mode = ObserverMode::shadow;
        else if (!std::strcmp(mode->valuestring, "ekf")) r.observer_mode = ObserverMode::ekf;
        else if (!std::strcmp(mode->valuestring, "ekf_ff")) r.observer_mode = ObserverMode::ekf_ff;
        else return fail("observer_mode");
    }
    if (const auto* defaults = cJSON_GetObjectItemCaseSensitive(root, "reference_defaults")) {
        if (r.op != Op::status || !cJSON_IsBool(defaults)) return fail("reference_defaults_status_only");
        r.reference_defaults = cJSON_IsTrue(defaults);
    }
    if (r.op == Op::wheel_configure) {
        const auto* wheel = cJSON_GetObjectItemCaseSensitive(root, "wheel");
        if (!cJSON_IsObject(wheel)) return fail("wheel_config_required");
        const auto* gain = cJSON_GetObjectItemCaseSensitive(wheel, "gain");
        if (!cJSON_IsNumber(gain) || !std::isfinite(gain->valuedouble) ||
            gain->valuedouble < .1 || gain->valuedouble > 10) return fail("wheel_gain_range");
        r.wheel_gain = static_cast<float>(gain->valuedouble);
    }
    if (r.op == Op::calibrate) {
        struct Parameter { const char* name; float CalibrationPlan::*member; };
        constexpr Parameter parameters[] = {{"current", &CalibrationPlan::current},
            {"max_current", &CalibrationPlan::max_current}, {"voltage", &CalibrationPlan::voltage_limit}};
        for (const auto parameter : parameters) {
            const auto* item = cJSON_GetObjectItemCaseSensitive(root, parameter.name);
            if (!item) continue;
            if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble)) return fail("calibration_parameters");
            r.calibration_plan.*(parameter.member) = static_cast<float>(item->valuedouble);
        }
        if (const char* error = validate_calibration_plan(r.calibration_plan)) return fail(error);
    }
#if CONFIG_KNOB_DIAGNOSTICS
    if (r.op == Op::diagnostic_restore_calibration) {
        const auto* encoder = cJSON_GetObjectItemCaseSensitive(root, "encoder");
        const auto* cal = cJSON_GetObjectItemCaseSensitive(root, "calibration");
        if (!cJSON_IsString(encoder) || std::strcmp(encoder->valuestring, encoder_config::name) ||
            !cJSON_IsObject(cal)) return fail("calibration_identity");
        const auto* valid = cJSON_GetObjectItemCaseSensitive(cal, "valid");
        const auto* direction = cJSON_GetObjectItemCaseSensitive(cal, "direction");
        const auto* poles = cJSON_GetObjectItemCaseSensitive(cal, "pole_pairs");
        const auto* zero = cJSON_GetObjectItemCaseSensitive(cal, "electrical_zero");
        if (!cJSON_IsTrue(valid) || !cJSON_IsNumber(direction) || !cJSON_IsNumber(poles) ||
            !cJSON_IsNumber(zero) || !std::isfinite(zero->valuedouble) ||
            (direction->valuedouble != -1 && direction->valuedouble != 1) || poles->valuedouble != 7)
            return fail("invalid_calibration");
        r.diagnostic_calibration = {true, direction->valueint, poles->valueint, static_cast<float>(zero->valuedouble)};
        if (!valid_calibration(r.diagnostic_calibration)) return fail("invalid_calibration");
    }
    if (r.op == Op::diagnostic_hold) {
        const auto* current = cJSON_GetObjectItemCaseSensitive(root, "current");
        if (!cJSON_IsNumber(current) || !std::isfinite(current->valuedouble) ||
            std::abs(current->valuedouble) < .04 || std::abs(current->valuedouble) > .25)
            return fail("diagnostic_hold_current_range");
        r.diagnostic.current = static_cast<float>(current->valuedouble);
    }
    if (r.op == Op::diagnose) {
        const auto* axis = cJSON_GetObjectItemCaseSensitive(root, "axis");
        if (axis && (!cJSON_IsString(axis) ||
            (std::strcmp(axis->valuestring, "d") && std::strcmp(axis->valuestring, "q"))))
            return fail("diagnostic_axis");
        const bool d_axis = axis && !std::strcmp(axis->valuestring, "d");
        const auto* profile = cJSON_GetObjectItemCaseSensitive(root, "profile");
        const bool flick = cJSON_IsString(profile) && !std::strcmp(profile->valuestring, "flick");
        const bool fast_flick = cJSON_IsString(profile) && !std::strcmp(profile->valuestring, "high_speed_flick");
        const char* keys[] = {"mode", "velocity", "current", "drive_ms", "observe_ms"};
        double values[5]{0, 0, .10, 600, 10000};
        for (int i = 0; i < 5; ++i) {
            const auto* item = cJSON_GetObjectItemCaseSensitive(root, keys[i]);
            // Positive d injection needs no velocity stimulus or haptic mode.
            if (d_axis && !item && i < 2) continue;
            if (fast_flick && !item && i >= 2) continue;
            if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble)) return fail("diagnostic_fields_required");
            values[i] = item->valuedouble;
        }
        if (values[0] < 0 || values[0] >= mode_count || std::floor(values[0]) != values[0] ||
            (d_axis ? values[1] != 0 : std::abs(values[1]) < (flick ? .3 : fast_flick ? 10. : 1.) ||
                std::abs(values[1]) > (fast_flick ? FlywheelEnvelope::maximum_speed : 60)) ||
            (fast_flick && (d_axis || values[0] != static_cast<int>(Mode::frictionless) ||
                values[2] > .12 || values[3] < 250 || values[3] > 1200)) ||
            values[2] < (d_axis ? .05 : .02) || values[2] > (d_axis ? 3 : .25) ||
            values[3] < 50 || values[3] > (d_axis ? 30000 : 3000) ||
            values[4] < (d_axis ? 100 : 500) || values[4] > (d_axis ? 1000 : 10000))
            return fail("diagnostic_range");
        r.diagnostic = {static_cast<Mode>(static_cast<int>(values[0])), static_cast<float>(values[1]),
            static_cast<float>(values[2]), static_cast<int>(values[3] * 1000), static_cast<int>(values[4] * 1000),
            d_axis ? DiagnosticAxis::d : DiagnosticAxis::q};
        if (profile) {
#if CONFIG_KNOB_CURRENT_TRACE
            if (!cJSON_IsString(profile)) return fail("diagnostic_profile");
            if (!std::strcmp(profile->valuestring, "step")) r.diagnostic.profile = DiagnosticProfile::step;
            else if (!std::strcmp(profile->valuestring, "release")) r.diagnostic.profile = DiagnosticProfile::release;
            else if (flick) r.diagnostic.profile = DiagnosticProfile::flick;
            else if (fast_flick) r.diagnostic.profile = DiagnosticProfile::high_speed_flick;
            else if (!std::strcmp(profile->valuestring, "compensated"))
                r.diagnostic.profile = DiagnosticProfile::compensated;
            else if (!std::strcmp(profile->valuestring, "touch")) {
                const auto* speed = cJSON_GetObjectItemCaseSensitive(root, "touch_velocity");
                if (!cJSON_IsNumber(speed) || !(std::abs(speed->valuedouble) <= 12))
                    return fail("diagnostic_range");
                r.diagnostic.profile = DiagnosticProfile::touch;
                r.diagnostic.touch_velocity = static_cast<float>(speed->valuedouble);
            } else if (!std::strcmp(profile->valuestring, "travel")) {
                const auto* travel = cJSON_GetObjectItemCaseSensitive(root, "travel_rad");
                if (!cJSON_IsNumber(travel) || !(travel->valuedouble >= .005 && travel->valuedouble <= 1.2))
                    return fail("diagnostic_range");
                r.diagnostic.profile = DiagnosticProfile::travel;
                r.diagnostic.travel_rad = static_cast<float>(travel->valuedouble);
            }
            else return fail("diagnostic_profile");
#else
            (void)profile;
            return fail("diagnostic_profile_unavailable");
#endif
        }
    }
    if (r.op == Op::diagnostic_read) {
        const auto* item = cJSON_GetObjectItemCaseSensitive(root, "offset");
        if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble) || item->valuedouble < 0 ||
            item->valuedouble > diagnostic_capacity || std::floor(item->valuedouble) != item->valuedouble)
            return fail("diagnostic_offset");
        r.diagnostic_offset = item->valueint;
    }
#endif
    if (r.op == Op::configure) {
        const auto* c = cJSON_GetObjectItemCaseSensitive(root, "config");
        if (!cJSON_IsObject(c)) return fail("config_required");
        // Voltage capacity follows the live bus. Reject an old client's knob
        // explicitly, instead of silently pretending that its limit applies.
        if (cJSON_GetObjectItemCaseSensitive(c, "voltage_limit")) return fail("voltage_limit_automatic");
        // Complete replacements avoid lost partial updates across reconnects.
        for (auto f : fields) {
            const auto* item = cJSON_GetObjectItemCaseSensitive(c, f.name);
            if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble)) return fail("config_field_missing");
            r.config.*(f.member) = static_cast<float>(item->valuedouble);
        }
        for (auto key : {"min_position", "max_position", "mode"}) {
            const auto* item = cJSON_GetObjectItemCaseSensitive(c, key);
            if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble) || std::abs(item->valuedouble) > 10000 || std::floor(item->valuedouble) != item->valuedouble) return fail("integer_required");
            if (!std::strcmp(key, "min_position")) r.config.min_position = item->valueint;
            else if (!std::strcmp(key, "max_position")) r.config.max_position = item->valueint;
            else r.config.mode = static_cast<Mode>(item->valueint);
        }
        if (const char* error = validate(r.config)) return fail(error);
        if (const auto* cogging = cJSON_GetObjectItemCaseSensitive(c, "cogging")) {
            if (const auto* error = decode_cogging_config(cogging, r.cogging_config)) return fail(error);
            r.cogging_update = true;
        }
        const auto* frictionless = cJSON_GetObjectItemCaseSensitive(c, "frictionless");
        if (frictionless) {
            if (!cJSON_IsObject(frictionless)) return fail("frictionless_config_required");
            for (auto f : frictionless_fields) {
                const auto* item = cJSON_GetObjectItemCaseSensitive(frictionless, f.name);
                if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble))
                    return fail("frictionless_field_missing");
                r.frictionless_config.*(f.member) = static_cast<float>(item->valuedouble);
            }
            if (const char* error = validate_frictionless(r.frictionless_config)) return fail(error);
            r.frictionless_update = true;
        }
        if (const auto* references = cJSON_GetObjectItemCaseSensitive(c, "reference_modes")) {
            if (const char* error = decode_reference_modes(references, r.reference_modes, r.reference_update_mask))
                return fail(error);
        }
    }
    cJSON_Delete(root); return nullptr;
}
cJSON* encode_reply(int id, const Reply& r) {
    cJSON* root = cJSON_CreateObject(); if (!root) return nullptr;
    const auto& s = r.snapshot;
    cJSON_AddNumberToObject(root, "id", id);
    cJSON_AddStringToObject(root, "device", "smartknob-s3");
    cJSON_AddNumberToObject(root, "protocol", 1);
    cJSON_AddNumberToObject(root, "control_stack_free", s.control_stack_free);
    cJSON_AddNumberToObject(root, "console_stack_free", uxTaskGetStackHighWaterMark(nullptr));
    cJSON_AddStringToObject(root, "firmware", "dma-v34-high-speed-flywheel");
    cJSON* wheel = cJSON_AddObjectToObject(root, "usb_wheel");
    const auto wheel_state = usb::wheel_status();
    cJSON_AddBoolToObject(wheel, "supported", true);
    cJSON_AddBoolToObject(wheel, "enabled", wheel_state.enabled);
    cJSON_AddBoolToObject(wheel, "mounted", wheel_state.mounted);
    cJSON_AddBoolToObject(wheel, "suspended", wheel_state.suspended);
    cJSON_AddBoolToObject(wheel, "ready", wheel_state.ready);
    cJSON_AddStringToObject(wheel, "output_mode", wheel_state.touchpad_mode ? "touchpad" : "wheel");
    cJSON_AddBoolToObject(wheel, "surface_enabled", wheel_state.surface_enabled);
    cJSON_AddNumberToObject(wheel, "touchpad_units_per_turn",
        usb::WheelTracker::steps_per_turn * usb::wheel_high_resolution * wheel_state.gain);
    cJSON_AddBoolToObject(wheel, "high_resolution_supported", true);
    cJSON_AddNumberToObject(wheel, "resolution_multiplier", wheel_state.resolution_multiplier);
    cJSON_AddNumberToObject(wheel, "gain", wheel_state.gain);
    cJSON_AddNumberToObject(wheel, "gain_min", usb::WheelTracker::minimum_gain);
    cJSON_AddNumberToObject(wheel, "gain_max", usb::WheelTracker::maximum_gain);
    cJSON_AddNumberToObject(wheel, "steps_per_turn", usb::WheelTracker::steps_per_turn * wheel_state.gain);
    cJSON_AddNumberToObject(wheel, "reports", wheel_state.reports);
    cJSON_AddNumberToObject(wheel, "steps", wheel_state.steps);
    cJSON_AddBoolToObject(root, "live_haptics_config", true);
    cJSON_AddNumberToObject(root, "config_transition_ms", 20);
    cJSON_AddNumberToObject(root, "reference_config_version", reference_config_version);
    cJSON_AddNumberToObject(root, "reference_current_limit", reference_current_limit);
    cJSON_AddStringToObject(root, "reference_haptic_model", "esp32_detent_v2");
    if (r.reference_defaults) {
        cJSON* defaults = compact_reference_modes(default_reference_modes());
        if (!defaults) { cJSON_Delete(root); return nullptr; }
        cJSON_AddItemToObject(root, "reference_defaults", defaults);
    }
    cJSON_AddNumberToObject(root, "mode_count", mode_count);
    const int mode = static_cast<int>(s.config.mode);
    constexpr const char* legacy_names[] = {"Free", "Detents", "Bounded", "Spring"};
    cJSON_AddStringToObject(root, "mode_name", mode < 4 ? legacy_names[mode] : reference_mode_name(mode - 4));
    cJSON_AddNumberToObject(root, "reference_preset", mode >= 4 ? mode - 4 : -1);
    cJSON* modes = cJSON_AddArrayToObject(root, "modes");
    for (int i = 0; i < mode_count; ++i)
        cJSON_AddItemToArray(modes, cJSON_CreateString(i < 4 ? legacy_names[i] : reference_mode_name(i - 4)));
    cJSON* hold = cJSON_AddObjectToObject(root, "frictionless");
    cJSON_AddNumberToObject(hold, "phase", s.frictionless_phase);
    cJSON_AddNumberToObject(hold, "reference", s.frictionless_reference);
    cJSON_AddNumberToObject(hold, "correction", s.frictionless_correction);
    cJSON_AddNumberToObject(hold, "feedforward", s.frictionless_feedforward);
    cJSON_AddBoolToObject(hold, "angle_compensation", s.config.mode == Mode::frictionless && s.cogging_active);
    const auto flywheel = s.cogging_config.for_mode(Mode::frictionless);
    cJSON_AddNumberToObject(hold, "cogging_gain", s.cogging_valid ? flywheel.gain * flywheel.enabled : 0);
    cJSON_AddNumberToObject(hold, "map_weight", s.frictionless_map_weight);
    cJSON_AddNumberToObject(hold, "feedback_weight", s.frictionless_feedback_weight);
    cJSON_AddBoolToObject(hold, "unloading", s.frictionless_unloading);
    const bool fast_wheel = s.flywheel_supported && s.config.mode == Mode::frictionless;
    const float max_hold = !s.flywheel_supported ? haptic_fade_start : !s.bus_voltage_valid ? 0 :
        fast_wheel && s.state == State::active ? s.flywheel.max_hold_speed :
        FlywheelEnvelope::capacity(s.effective_voltage_limit);
    const auto reason = fast_wheel && s.state == State::active ? s.flywheel.reason :
        s.flywheel_supported && max_hold < FlywheelEnvelope::maximum_speed ? FlywheelLimit::voltage :
        FlywheelLimit::none;
    cJSON_AddNumberToObject(hold, "max_hold_speed", max_hold);
    cJSON_AddNumberToObject(hold, "voltage_margin", s.effective_voltage_limit - std::hypot(s.voltage_d, s.voltage_q));
    cJSON_AddStringToObject(hold, "limit_reason", reason == FlywheelLimit::speed ? "speed" :
        reason == FlywheelLimit::voltage ? "voltage" : reason == FlywheelLimit::current ? "current" :
        reason == FlywheelLimit::observer ? "observer" : "none");
    cJSON_AddBoolToObject(hold, "coasting", fast_wheel && s.flywheel.coasting);
    if (!encode_cogging_status(root, s.cogging_valid, s.cogging_active, s.cogging_current, s.cogging_quality,
                               s.cogging_report, r.cogging_table, r.cogging_offset)) {
        cJSON_Delete(root); return nullptr;
    }
    cJSON_AddStringToObject(root, "pwm_profile", pwm_profile_name);
    const auto* app = esp_app_get_description();
    char app_sha256[65]{};
    constexpr char hex[] = "0123456789abcdef";
    for (size_t i = 0; i < sizeof(app->app_elf_sha256); ++i) {
        app_sha256[2 * i] = hex[app->app_elf_sha256[i] >> 4];
        app_sha256[2 * i + 1] = hex[app->app_elf_sha256[i] & 15];
    }
    cJSON_AddStringToObject(root, "app_elf_sha256", app_sha256);
    cJSON_AddStringToObject(root, "current_sampling", Board::staggered_sampling ?
        "pwm_staggered_adc_done_experimental" : "pwm_triggered_adc_gdma");
    cJSON_AddNumberToObject(root, "current_phase_skew_us", s.phase_skew_us);
    cJSON_AddBoolToObject(root, "adc_sample_valid", s.adc_sample_valid);
    cJSON_AddNumberToObject(root, "adc_reject_reasons", s.adc_reject_reasons);
    cJSON* reject_counts = cJSON_AddObjectToObject(root, "adc_reject_counts");
    constexpr const char* reject_names[] = {
        "transport", "trigger", "pwm_tracking", "burst_timing", "phase_window", "pair_change"};
    for (size_t i = 0; i < s.adc_reject_counts.size(); ++i)
        cJSON_AddNumberToObject(reject_counts, reject_names[i], s.adc_reject_counts[i]);
    cJSON_AddBoolToObject(root, "sampling_restart_required", s.sampling_restart_required);
    cJSON_AddNumberToObject(root, "adc_completed_mask", s.adc_completed_mask);
    cJSON_AddNumberToObject(root, "adc_done_mask", s.adc_done_mask);
    cJSON_AddNumberToObject(root, "adc_done_raw_mask", s.adc_done_raw_mask);
    cJSON_AddNumberToObject(root, "adc_done_down_mask", s.adc_done_down_mask);
    numeric_array(root, "adc_done_ticks", s.adc_done_ticks);
    numeric_array(root, "adc_done_words", s.adc_done_words);
    numeric_array(root, "adc_armed_words", s.adc_armed_words);
    numeric_array(root, "adc_current_words", s.adc_current_words);
    numeric_array(root, "adc_done_elapsed_us", s.adc_done_elapsed_us);
    cJSON_AddNumberToObject(root, "adc_window_after_mask", s.adc_window_after_mask);
    numeric_array(root, "adc_trigger_elapsed_us", s.adc_trigger_elapsed_us);
    auto* before = cJSON_AddArrayToObject(root, "adc_pwm_compare_before");
    auto* after = cJSON_AddArrayToObject(root, "adc_pwm_compare_after");
    for (int slot = 0; slot < 3; ++slot) {
        auto* before_row = cJSON_CreateArray(); auto* after_row = cJSON_CreateArray();
        for (int p = 0; p < 3; ++p) {
            cJSON_AddItemToArray(before_row, cJSON_CreateNumber(s.adc_pwm_compare_before[slot][p]));
            cJSON_AddItemToArray(after_row, cJSON_CreateNumber(s.adc_pwm_compare_after[slot][p]));
        }
        cJSON_AddItemToArray(before, before_row); cJSON_AddItemToArray(after, after_row);
    }
    cJSON_AddNumberToObject(root, "control_nominal_hz", Board::control_hz);
    cJSON_AddNumberToObject(root, "encoder_nominal_hz", Board::encoder_hz);
    cJSON_AddNumberToObject(root, "pwm_hz", Board::pwm_hz);
    cJSON_AddNumberToObject(root, "pwm_half_period_ticks", Board::half_period);
    cJSON_AddNumberToObject(root, "pwm_resolution_hz", Board::resolution);
    cJSON_AddNumberToObject(root, "pwm_duty_floor", pwm_zero_clamp ? 0 : duty_floor);
    cJSON_AddNumberToObject(root, "pwm_min_active_duty", duty_floor);
    cJSON_AddBoolToObject(root, "pwm_zero_clamp", pwm_zero_clamp);
    cJSON_AddNumberToObject(root, "pwm_duty_ceiling", duty_ceiling);
    cJSON_AddBoolToObject(root, "voltage_limit_automatic", true);
    cJSON_AddNumberToObject(root, "max_voltage_limit", max_output_voltage(s.bus_voltage_used));
    cJSON_AddNumberToObject(root, "available_voltage_limit", max_output_voltage(s.bus_voltage_used));
    cJSON_AddNumberToObject(root, "configured_max_voltage_limit", max_output_voltage(s.config.bus_voltage));
    cJSON_AddNumberToObject(root, "effective_voltage_limit", s.effective_voltage_limit);
    cJSON_AddBoolToObject(root, "bus_voltage_sensing", BusVoltageMonitor::enabled);
    cJSON_AddStringToObject(root, "bus_voltage_source", BusVoltageMonitor::enabled ? "adc2_gpio11" : "configured");
    cJSON_AddNumberToObject(root, "bus_voltage", s.bus_voltage_used);
    cJSON_AddBoolToObject(root, "bus_voltage_valid", s.bus_voltage_valid);
    cJSON_AddNumberToObject(root, "bus_voltage_age_us", s.bus_voltage_age_us);
    cJSON_AddNumberToObject(root, "bus_voltage_raw", s.bus_sample.raw);
    cJSON_AddNumberToObject(root, "bus_voltage_adc_mv", s.bus_sample.millivolts);
    cJSON_AddNumberToObject(root, "bus_voltage_measured", s.bus_sample.volts);
    cJSON_AddNumberToObject(root, "bus_voltage_error", s.bus_sample.error);
    cJSON_AddNumberToObject(root, "bus_voltage_divider", BusVoltageMonitor::divider_ratio);
    if (BusVoltageMonitor::enabled) {
        cJSON_AddNumberToObject(root, "bus_voltage_comparisons", s.bus_sample.comparisons);
        cJSON_AddNumberToObject(root, "bus_voltage_raw_steps", s.bus_sample.raw_steps);
        cJSON_AddNumberToObject(root, "bus_voltage_filtered_steps", s.bus_sample.filtered_steps);
    }
    cJSON_AddStringToObject(root, "detent_profile", "smart_knob");
    cJSON_AddBoolToObject(root, "detent_quiet_velocity", false);
    cJSON_AddBoolToObject(root, "haptic_position_filter", false);
    cJSON_AddBoolToObject(root, "current_target_slew", false);
    cJSON_AddNumberToObject(root, "host_lease_ms", CONFIG_KNOB_HOST_LEASE_MS);
    const auto& obs = s.observer;
    if (obs.mode == ObserverMode::ekf_ff) {
        // This is the interior detent envelope. Keep it separate from the
        // configured current, electrical foldback and common haptic fade.
        const int preset = mode - reference_mode_first;
        const float strength = preset >= 0 && preset < reference_config_count
            ? s.reference_modes[preset].strength : s.config.strength;
        const float width = preset >= 0 && preset < reference_config_count
            ? s.reference_modes[preset].width : s.config.width;
        const auto response = WindingFeedforward::response(strength, width, s.config.current_limit,
            s.effective_voltage_limit, s.detent_speed, s.velocity_fast, s.velocity_fast, s.reversal_speed);
        auto* limits = cJSON_AddObjectToObject(root, "detent_limits");
        cJSON_AddNumberToObject(limits, "speed", s.detent_speed);
        cJSON_AddNumberToObject(limits, "reversal_speed", s.reversal_speed);
        cJSON_AddNumberToObject(limits, "current_limit", response.current_limit);
        cJSON_AddNumberToObject(limits, "spring_limit", response.spring_limit);
        const float strength_limit = s.state == State::active ?
            std::min(response.strength_limit, s.detent_strength_limit) : response.strength_limit;
        cJSON_AddNumberToObject(limits, "strength_limit", strength_limit);
        cJSON_AddNumberToObject(limits, "damping_floor", response.damping_floor);
    }
    cJSON_AddNumberToObject(root, "current_feedforward_ohms",
        obs.mode == ObserverMode::ekf_ff ? WindingFeedforward::ohms : CONFIG_KNOB_PHASE_RESISTANCE_MILLIOHM * .001);
    const bool valid_estimate = s.current_valid && obs.estimate.valid();
    cJSON* observer = cJSON_AddObjectToObject(root, "current_observer");
    const char* observer_modes[] = {"raw", "shadow", "ekf", "ekf_ff"};
    const char* results[] = {"off", "seed", "tracked", "gap", "mismatch", "invalid", "single_phase"};
    cJSON_AddStringToObject(observer, "mode", observer_modes[static_cast<int>(obs.mode)]);
    cJSON_AddStringToObject(observer, "result", results[static_cast<int>(s.current_valid ?
        obs.estimate.result : ObserverResult::off)]);
    cJSON_AddBoolToObject(observer, "available", obs.available);
    cJSON_AddBoolToObject(observer, "valid", valid_estimate);
    cJSON_AddBoolToObject(observer, "used", valid_estimate && obs.used);
    cJSON_AddNumberToObject(observer, "id", valid_estimate ? obs.estimate.dq.d : 0);
    cJSON_AddNumberToObject(observer, "iq", valid_estimate ? obs.estimate.dq.q : 0);
    if (valid_estimate) {
        array(observer, "currents", obs.estimate.currents());
        numeric_array(observer, "phases", obs.phases);
        numeric_array(observer, "innovation_a", obs.estimate.residual);
        cJSON_AddNumberToObject(observer, "common_a", obs.estimate.common_a);
        numeric_array(observer, "disturbance_v", obs.estimate.disturbance_v);
    }
    cJSON_AddNumberToObject(observer, "resistance_ohm", valid_estimate ? obs.estimate.resistance : 0);
    cJSON_AddNumberToObject(observer, "updates", obs.updates);
    cJSON_AddNumberToObject(observer, "applied", obs.applied);
    cJSON_AddNumberToObject(observer, "gaps", obs.gaps);
    cJSON_AddNumberToObject(observer, "mismatches", obs.mismatches);
    cJSON_AddNumberToObject(observer, "single_phase", obs.single_phase);
    cJSON_AddNumberToObject(observer, "downweighted", obs.downweighted);
    cJSON_AddNumberToObject(observer, "fallback_limited", obs.fallback_limited);
    cJSON_AddNumberToObject(observer, "recovery_limited", obs.recovery_limited);
    cJSON_AddNumberToObject(observer, "invalid", obs.invalid);
    constexpr double cycles_per_us = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    cJSON_AddNumberToObject(observer, "mean_us", obs.calls ? obs.total_cycles / cycles_per_us / obs.calls : 0);
    cJSON_AddNumberToObject(observer, "max_us", obs.max_cycles / cycles_per_us);
    cJSON_AddNumberToObject(root, "reset_reason", esp_reset_reason());
    cJSON_AddNumberToObject(root, "uptime_ms", esp_timer_get_time() / 1000);
    cJSON_AddNumberToObject(root, "minimum_free_heap", esp_get_minimum_free_heap_size());
    cJSON_AddNumberToObject(root, "current_limit_max", max_motor_current);
    cJSON_AddNumberToObject(root, "strength_max", max_haptic_strength);
    cJSON_AddNumberToObject(root, "current_absolute_trip", absolute_current_trip);
    cJSON_AddNumberToObject(root, "current_peak_trip", peak_current_trip);
    cJSON_AddNumberToObject(root, "current_peak_trip_ms", current_peak_trip_us / 1000.0);
    cJSON_AddNumberToObject(root, "current_overload_trip_ms", current_overload_trip_us / 1000.0);
    cJSON_AddNumberToObject(root, "current_trip_recovery_ratio", current_trip_recovery_ratio);
    cJSON_AddNumberToObject(root, "current_trip_limit", s.current_trip_limit);
    cJSON_AddNumberToObject(root, "current_target_limit", s.current_target_limit);
    cJSON_AddBoolToObject(root, "current_limited", s.current_limited);
    cJSON_AddBoolToObject(root, "quiet_output", s.quiet_output);
    cJSON_AddNumberToObject(root, "haptic_scale", s.haptic_scale);
    cJSON_AddBoolToObject(root, "speed_limited", s.speed_limited);
    if (s.endstop_released_turns > 0)
        cJSON_AddNumberToObject(root, "endstop_released_turns", s.endstop_released_turns);
    cJSON_AddBoolToObject(root, "haptic_paused", s.haptic_paused);
    cJSON_AddNumberToObject(root, "haptic_fade_start", fast_wheel ? max_hold : haptic_fade_start);
    cJSON_AddNumberToObject(root, "haptic_speed_cutoff", fast_wheel ? max_hold + FlywheelEnvelope::fade_band : haptic_speed_cutoff);
    cJSON_AddNumberToObject(root, "haptic_resume_speed", fast_wheel ? max_hold : haptic_resume_speed);
    cJSON_AddNumberToObject(root, "haptic_resume_hold_ms", (fast_wheel ? FlywheelEnvelope::resume_s : haptic_resume_hold_s) * 1000);
    cJSON_AddNumberToObject(root, "haptic_fade_in_ms", (fast_wheel ? FlywheelEnvelope::fade_in_s : haptic_fade_in_s) * 1000);
    cJSON_AddNumberToObject(root, "detent_assist_fade_start", detent_assist_fade_start);
    cJSON_AddNumberToObject(root, "detent_assist_cutoff", detent_assist_cutoff);
    cJSON_AddNumberToObject(root, "elastic_min_damping", elastic_min_damping);
    cJSON_AddBoolToObject(root, "fault_current_valid", s.fault_current_valid);
    cJSON_AddNumberToObject(root, "fault_current_trip_limit", s.fault_current_trip_limit);
    array(root, "fault_currents", s.fault_currents);
    if (s.state == State::fault) {
        cJSON_AddStringToObject(root, "fault_from", state_name(s.fault_from));
        cJSON* motion = cJSON_AddObjectToObject(root, "fault_motion");
        cJSON_AddNumberToObject(motion, "angle", s.fault_angle);
        cJSON_AddNumberToObject(motion, "velocity", s.fault_velocity);
        cJSON_AddNumberToObject(motion, "velocity_fast", s.fault_velocity_fast);
        cJSON_AddNumberToObject(motion, "recent_speed", s.fault_detent_speed);
        cJSON_AddNumberToObject(motion, "reversal_speed", s.fault_reversal_speed);
        cJSON_AddNumberToObject(motion, "target", s.fault_target);
    }
#if CONFIG_KNOB_CONSOLE_UART
    cJSON_AddStringToObject(root, "transport", "uart0");
#else
    cJSON_AddStringToObject(root, "transport", "usb_otg_cdc");
#endif
    cJSON_AddStringToObject(root, "encoder", encoder_config::name);
    cJSON_AddStringToObject(root, "encoder_interface", encoder_config::transport);
    cJSON_AddNumberToObject(root, "encoder_resolution_bits", encoder_config::resolution_bits);
    cJSON_AddBoolToObject(root, "encoder_dma", encoder_config::uses_dma);
#if CONFIG_KNOB_ALLOW_WEAK_MAGNET
    cJSON_AddBoolToObject(root, "weak_magnet_allowed", encoder_config::kind == EncoderKind::as5600);
#else
    cJSON_AddBoolToObject(root, "weak_magnet_allowed", false);
#endif
    cJSON_AddBoolToObject(root, "ok", !r.error);
    if (r.error) cJSON_AddStringToObject(root, "error", r.error);
    cJSON_AddStringToObject(root, "state", state_name(s.state));
    cJSON_AddStringToObject(root, "fault", s.fault);
#if CONFIG_KNOB_DIAGNOSTICS
    cJSON* diagnostic = cJSON_AddObjectToObject(root, "diagnostic");
    cJSON_AddStringToObject(diagnostic, "axis", s.diagnostic.axis == DiagnosticAxis::d ? "d" : "q");
    cJSON_AddStringToObject(diagnostic, "reference", s.diagnostic.axis == DiagnosticAxis::d ? "fixed_start_angle" : "rotor");
    cJSON_AddBoolToObject(diagnostic, "busy", s.diagnostic.busy);
    cJSON_AddBoolToObject(diagnostic, "cancelled", s.diagnostic.cancelled);
    cJSON_AddNumberToObject(diagnostic, "stage", s.diagnostic.stage);
    cJSON_AddNumberToObject(diagnostic, "count", s.diagnostic.count);
    cJSON_AddNumberToObject(diagnostic, "peak_speed", s.diagnostic.peak_speed);
    cJSON_AddNumberToObject(diagnostic, "peak_current", s.diagnostic.peak_current);
    cJSON_AddNumberToObject(diagnostic, "muted_samples", s.diagnostic.muted_samples);
    cJSON_AddBoolToObject(diagnostic, "recovered", s.diagnostic.recovered);
#if CONFIG_KNOB_CURRENT_TRACE
    cJSON_AddBoolToObject(diagnostic, "current_trace_supported", true);
    cJSON_AddBoolToObject(diagnostic, "high_speed_flick_supported", s.flywheel_supported);
    cJSON_AddNumberToObject(diagnostic, "tracking_samples", s.diagnostic.tracking_samples);
    cJSON_AddNumberToObject(diagnostic, "saturated_samples", s.diagnostic.saturated_samples);
    cJSON_AddNumberToObject(diagnostic, "limited_samples", s.diagnostic.limited_samples);
    cJSON_AddBoolToObject(diagnostic, "lost_hold", s.diagnostic.lost_hold);
    if (s.diagnostic.min_bus_us >= 0) {
        cJSON_AddNumberToObject(diagnostic, "min_bus_voltage", s.diagnostic.min_bus_voltage);
        cJSON_AddNumberToObject(diagnostic, "min_bus_us", s.diagnostic.min_bus_us);
        cJSON_AddNumberToObject(diagnostic, "min_hold_speed", s.diagnostic.min_hold_speed);
    }
    if (s.diagnostic.tracking_samples) {
        const float n = s.diagnostic.tracking_samples;
        const float mean_error = s.diagnostic.speed_sum / n;
        cJSON_AddNumberToObject(diagnostic, "tracking_speed_std",
            std::sqrt(std::max(0.f, s.diagnostic.squared_error / n - mean_error * mean_error)));
    }
    cJSON_AddBoolToObject(diagnostic, "travel_supported", true);
    if (s.diagnostic.travel_handoff_us) {
        cJSON_AddNumberToObject(diagnostic, "travel_handoff_us", s.diagnostic.travel_handoff_us);
        const auto& tail = s.diagnostic.tail;
        cJSON_AddNumberToObject(diagnostic, "tail_samples", tail.count);
        cJSON_AddNumberToObject(diagnostic, "tail_span_rad", tail.high - tail.low);
        cJSON_AddNumberToObject(diagnostic, "tail_peak_fast", tail.peak_fast);
        cJSON_AddNumberToObject(diagnostic, "tail_rms_fast", tail.count ? std::sqrt(tail.sum_squared / tail.count) : 0);
    }
#endif
    if (r.diagnostic_count) {
        cJSON_AddNumberToObject(diagnostic, "offset", r.diagnostic_offset);
        cJSON* samples = cJSON_AddArrayToObject(diagnostic, "samples");
#if CONFIG_KNOB_CURRENT_TRACE
        cJSON* traces = cJSON_AddArrayToObject(diagnostic, "current_trace");
#endif
        for (int i = 0; i < r.diagnostic_count; ++i) {
            const auto& v = r.diagnostic_samples[i];
            const double row[] = {double(v.elapsed_us), v.angle, v.velocity, v.target, v.iq, v.id,
                                  v.scale, v.voltage_q, v.phase_peak, double(v.flags), v.velocity_fast, v.voltage_d,
                                  double(v.adc_raw_a), double(v.adc_raw_b),
                                  double(v.sample_start_tick), double(v.sample_end_tick), v.target_d};
            // Preserve q columns 0..15 and d's target at column 16.
            cJSON* sample = cJSON_CreateDoubleArray(row, s.diagnostic.axis == DiagnosticAxis::d ? 17 : 16);
            if (s.diagnostic.axis != DiagnosticAxis::d) {
                for (float value : {v.hold_phase, v.hold_reference, v.hold_correction, v.hold_feedforward})
                    cJSON_AddItemToArray(sample, cJSON_CreateNumber(value));
            }
            cJSON_AddItemToArray(samples, sample);
#if CONFIG_KNOB_CURRENT_TRACE
            const auto& t = v.trace;
            const double trace[] = {double(t.sample_us), double(t.latch), double(t.skew_us), t.electrical, t.bus,
                double(t.compare[0][0]), double(t.compare[0][1]), double(t.compare[0][2]),
                double(t.compare[1][0]), double(t.compare[1][1]), double(t.compare[1][2]),
                double(t.compare[2][0]), double(t.compare[2][1]), double(t.compare[2][2]),
                t.id, t.iq, t.resistance, double(t.observer_result), double(t.used),
                t.observer_cycles / cycles_per_us};
            cJSON_AddItemToArray(traces, cJSON_CreateDoubleArray(trace, std::size(trace)));
#endif
        }
    }
#endif
    cJSON_AddStringToObject(root, "hardware_detail", s.hardware_detail);
    cJSON_AddNumberToObject(root, "hardware_error", s.hardware_error);
    cJSON_AddNumberToObject(root, "encoder_error", s.encoder_error);
    cJSON_AddNumberToObject(root, "fault_magnet", s.fault_magnet);
    cJSON_AddNumberToObject(root, "encoder_failures", s.encoder_failures);
    cJSON_AddNumberToObject(root, "encoder_retries", s.encoder_retries);
    cJSON_AddNumberToObject(root, "voltage_d", s.voltage_d);
    cJSON_AddNumberToObject(root, "voltage_q", s.voltage_q);
    cJSON_AddNumberToObject(root, "angle", s.angle); cJSON_AddNumberToObject(root, "velocity", s.velocity);
    cJSON_AddNumberToObject(root, "velocity_fast", s.velocity_fast);
    cJSON_AddNumberToObject(root, "position", s.position); cJSON_AddNumberToObject(root, "sub_position", s.sub_position);
    cJSON_AddNumberToObject(root, "iq", s.iq); cJSON_AddNumberToObject(root, "id_current", s.id);
    cJSON_AddNumberToObject(root, "target", s.target); cJSON_AddNumberToObject(root, "magnet", s.magnet);
    cJSON_AddNumberToObject(root, "target_d", s.target_d);
    cJSON_AddBoolToObject(root, "current_valid", s.current_valid);
    cJSON_AddNumberToObject(root, "rejected_samples", s.rejected);
    cJSON_AddNumberToObject(root, "reused_samples", s.reused_samples);
    cJSON_AddNumberToObject(root, "missed_samples", s.missed_samples);
    cJSON_AddNumberToObject(root, "timing_skips", s.timing_skips);
    cJSON_AddNumberToObject(root, "adc_timing_skips", s.adc_timing_skips);
    cJSON_AddNumberToObject(root, "encoder_timing_skips", s.encoder_timing_skips);
    cJSON_AddNumberToObject(root, "sampling_recoveries", s.sampling_recoveries);
    cJSON_AddNumberToObject(root, "pwm_deferred", s.pwm_deferred);
    cJSON_AddNumberToObject(root, "pwm_peak_duty", s.pwm_peak_duty);
    cJSON_AddNumberToObject(root, "pwm_full_duty_cycles", s.pwm_full_duty_cycles);
    cJSON_AddNumberToObject(root, "control_cycles", s.control_cycles);
    cJSON_AddNumberToObject(root, "control_hz", s.control_hz);
    cJSON_AddNumberToObject(root, "control_interval_us", s.control_interval_us);
    cJSON_AddNumberToObject(root, "control_max_us", s.control_max_us);
    cJSON_AddNumberToObject(root, "encoder_age_us", s.encoder_age_us);
    cJSON_AddNumberToObject(root, "encoder_age_max_us", s.encoder_age_max_us);
    const double dma_words[] = {double(s.adc_dma_words[0]), double(s.adc_dma_words[1])};
    cJSON_AddItemToObject(root, "adc_dma_words", cJSON_CreateDoubleArray(dma_words, 2));
    numeric_array(root, "adc_slot_words", s.adc_slot_words);
    numeric_array(root, "adc_trigger_ticks", s.adc_trigger_ticks);
    numeric_array(root, "adc_callback_ticks", s.adc_callback_ticks);
    numeric_array(root, "adc_trigger_sar", s.adc_trigger_sar);
    numeric_array(root, "adc_callback_sar", s.adc_callback_sar);
    numeric_array(root, "adc_callback_elapsed_us", s.adc_callback_elapsed_us);
    cJSON_AddNumberToObject(root, "adc_slot_mask", s.adc_slot_mask);
    cJSON_AddNumberToObject(root, "adc_trigger_down_mask", s.adc_trigger_down_mask);
    cJSON_AddNumberToObject(root, "adc_callback_down_mask", s.adc_callback_down_mask);
    numeric_array(root, "pwm_compare_before", s.pwm_compare_before);
    numeric_array(root, "pwm_compare_after", s.pwm_compare_after);
    cJSON_AddNumberToObject(root, "pwm_latch_sequence", s.pwm_latch_sequence);
    cJSON_AddBoolToObject(root, "pwm_compare_valid", s.pwm_compare_valid);
    cJSON_AddNumberToObject(root, "pwm_apply_delay_us", s.pwm_apply_delay_us);
    cJSON_AddNumberToObject(root, "sample_us", s.sample_us); cJSON_AddNumberToObject(root, "loop_us", s.loop_us);
    cJSON_AddNumberToObject(root, "encoder_us", s.encoder_us);
    cJSON_AddNumberToObject(root, "control_us", s.control_us);
    if (s.fault_sample_interval_us) {
        cJSON* sample = cJSON_AddObjectToObject(root, "fault_sample");
        cJSON_AddNumberToObject(sample, "interval_us", s.fault_sample_interval_us);
        cJSON_AddNumberToObject(sample, "age_us", s.fault_sample_age_us);
        cJSON_AddNumberToObject(sample, "start_tick", s.fault_sample_start_tick);
        cJSON_AddNumberToObject(sample, "end_tick", s.fault_sample_end_tick);
        cJSON_AddNumberToObject(sample, "duration_us", s.fault_sample_us);
        cJSON_AddBoolToObject(sample, "valid", s.fault_sample_valid);
        if (s.fault_adc_captured) {
            const double fault_words[] = {double(s.fault_adc_dma_words[0]), double(s.fault_adc_dma_words[1])};
            cJSON_AddItemToObject(sample, "adc_dma_words", cJSON_CreateDoubleArray(fault_words, 2));
            cJSON_AddItemToObject(sample, "adc_raw", cJSON_CreateIntArray(s.fault_adc_raw.data(), 2));
            cJSON_AddItemToObject(sample, "adc_phase", cJSON_CreateIntArray(s.fault_adc_phase.data(), 2));
        }
    }
    cJSON_AddNumberToObject(root, "sample_start_tick", s.sample_start_tick); cJSON_AddNumberToObject(root, "sample_end_tick", s.sample_end_tick);
    array(root, "currents", s.currents); array(root, "sense_volts", s.volts); array(root, "offsets", s.offsets); array(root, "duty", s.duty);
    cJSON* config = cJSON_AddObjectToObject(root, "config");
    cJSON* references = compact_reference_modes(s.reference_modes);
    if (!config || !references) { cJSON_Delete(references); cJSON_Delete(root); return nullptr; }
    cJSON_AddItemToObject(config, "reference_modes", references);
    if (!encode_cogging_config(config, s.cogging_config)) { cJSON_Delete(root); return nullptr; }
    for (auto f : fields) cJSON_AddNumberToObject(config, f.name, s.config.*(f.member));
    cJSON* frictionless = cJSON_AddObjectToObject(config, "frictionless");
    for (auto f : frictionless_fields) cJSON_AddNumberToObject(frictionless, f.name, s.frictionless_config.*(f.member));
    cJSON_AddNumberToObject(config, "mode", static_cast<int>(s.config.mode));
    cJSON_AddNumberToObject(config, "min_position", s.config.min_position); cJSON_AddNumberToObject(config, "max_position", s.config.max_position);
    cJSON* cal = cJSON_AddObjectToObject(root, "calibration");
    cJSON_AddBoolToObject(cal, "valid", s.calibration.valid); cJSON_AddNumberToObject(cal, "direction", s.calibration.direction);
    cJSON_AddNumberToObject(cal, "pole_pairs", s.calibration.pole_pairs); cJSON_AddNumberToObject(cal, "electrical_zero", s.calibration.electrical_zero);
    cJSON* quality = cJSON_AddObjectToObject(root, "calibration_quality");
    cJSON_AddStringToObject(quality, "method", s.calibration_quality.method == 1 ? "bidirectional_v1" : "legacy_or_unverified");
    cJSON_AddBoolToObject(quality, "verified", s.calibration_quality.method == 1);
    quality_fields(quality, s.calibration_quality);
    cJSON* report = cJSON_AddObjectToObject(root, "calibration_report");
    cJSON_AddStringToObject(report, "method", "bidirectional_v1");
    cJSON_AddStringToObject(report, "stage", s.calibration_report.stage);
    cJSON_AddStringToObject(report, "error", s.calibration_report.error);
    cJSON_AddBoolToObject(report, "passed", s.calibration_report.passed);
    cJSON_AddBoolToObject(report, "cancelled", s.calibration_report.cancelled);
    cJSON_AddNumberToObject(report, "attempts", s.calibration_report.attempts);
    cJSON_AddNumberToObject(report, "point", s.calibration_report.point);
    cJSON_AddNumberToObject(report, "elapsed_s", s.calibration_report.elapsed_s);
    cJSON_AddNumberToObject(report, "zero_forward", s.calibration_report.zero_forward);
    cJSON_AddNumberToObject(report, "zero_reverse", s.calibration_report.zero_reverse);
    cJSON_AddNumberToObject(report, "observed_angle", s.calibration_report.observed_angle);
    cJSON_AddNumberToObject(report, "observed_command", s.calibration_report.observed_command);
    cJSON_AddNumberToObject(report, "mechanical_range", s.calibration_report.mechanical_range);
    cJSON_AddNumberToObject(report, "mechanical_range_limit", CalibrationSequence::maximum_mechanical_range);
    cJSON_AddItemToObject(report, "verification_errors", cJSON_CreateFloatArray(
        s.calibration_report.verification_errors.data(), s.calibration_report.verification_samples));
    cJSON_AddNumberToObject(report, "observed_d", s.calibration_report.observed_d);
    cJSON_AddNumberToObject(report, "observed_q", s.calibration_report.observed_q);
    cJSON_AddNumberToObject(report, "tracking_error", s.calibration_report.tracking_error);
    cJSON_AddNumberToObject(report, "saturation_fraction", s.calibration_report.saturation_fraction);
    quality_fields(report, s.calibration_report.quality);
    for (unsigned phase = 0; phase < 3; ++phase) {
        const char* key = phase == 0 ? "phase_a_response" : phase == 1 ? "phase_b_response" : "phase_c_response";
        array(report, key, s.calibration_report.phase_response[phase]);
        const char* reverse_key = phase == 0 ? "phase_a_reverse" : phase == 1 ? "phase_b_reverse" : "phase_c_reverse";
        array(report, reverse_key, s.calibration_report.reverse_phase_response[phase]);
    }
    array(root, "offset_noise_a", s.offset_noise_a);
    array(root, "offset_sem_a", s.offset_sem_a);
    array(root, "offset_drift_a", s.offset_drift_a);
    return root;
}
bool load_settings(Snapshot& state, CoggingTable& table) {
    auto& c = state.config;
    auto& cal = state.calibration;
    auto& quality = state.calibration_quality;
    auto& frictionless = state.frictionless_config;
    auto& reference_modes = state.reference_modes;
    nvs_handle_t handle;
    if (nvs_open("smartknob", NVS_READONLY, &handle) != ESP_OK) return false;
    Stored data{}; size_t length = sizeof(data);
    const auto err = nvs_get_blob(handle, "settings_v1", &data, &length);
    StoredQuality saved_quality{}; size_t quality_length = sizeof(saved_quality);
    const auto quality_error = nvs_get_blob(handle, "cal_quality", &saved_quality, &quality_length);
    StoredFrictionless saved_frictionless{}; size_t frictionless_length = sizeof(saved_frictionless);
    const auto frictionless_error = nvs_get_blob(handle, "frictionless_v1", &saved_frictionless, &frictionless_length);
    StoredReferenceModes saved_references{}; size_t reference_length = sizeof(saved_references);
    const auto reference_error = nvs_get_blob(handle, "reference_v2", &saved_references, &reference_length);
    StoredReferenceModesV1 legacy_references{}; size_t legacy_reference_length = sizeof(legacy_references);
    const auto legacy_reference_error = nvs_get_blob(handle, "reference_v1", &legacy_references, &legacy_reference_length);
    SavedCogging cogging{};
    size_t cogging_length = sizeof(cogging);
    const auto cogging_error = nvs_get_blob(handle, "cogging_v1", &cogging, &cogging_length);
    nvs_close(handle);
    if (err != ESP_OK || length != sizeof(data) ||
        data.crc != esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&data), offsetof(Stored, crc))) return false;
    if (!restore_encoder_settings(data.version, data.config, data.calibration,
                                  encoder_config::calibration_id, c, cal)) return false;
    quality = {};
    if (quality_error == ESP_OK && quality_length == sizeof(saved_quality) &&
        saved_quality.crc == esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&saved_quality), offsetof(StoredQuality, crc)) &&
        quality_matches(saved_quality.record, cal, encoder_config::calibration_id, c.sense_gain))
        quality = saved_quality.record.quality;
    state.cogging_valid = false;
    state.cogging_quality = {};
    state.cogging_config = {};
    if (cogging_error == ESP_OK && cogging_length == sizeof(cogging) &&
        cogging.crc == esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&cogging), offsetof(SavedCogging, crc)) &&
        cogging.matches(cal, encoder_config::calibration_id, c.sense_gain, quality.method == calibration_quality_method)) {
        state.cogging_config = cogging.config();
        if (cogging.valid) {
            state.cogging_valid = true;
            state.cogging_quality = cogging.quality;
            table = cogging.table;
        }
    }
    frictionless = {};
    if (frictionless_error == ESP_OK && frictionless_length == sizeof(saved_frictionless) &&
        saved_frictionless.version == 1 && !validate_frictionless(saved_frictionless.config) &&
        saved_frictionless.crc == esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&saved_frictionless), offsetof(StoredFrictionless, crc)))
        frictionless = saved_frictionless.config;
    // Missing, incompatible or damaged reference records use factory presets;
    // they never invalidate the original electrical settings or calibration.
    reference_modes = default_reference_modes();
    if (reference_error == ESP_OK && reference_length == sizeof(saved_references) &&
        saved_references.version == reference_config_version &&
        saved_references.crc == esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&saved_references), offsetof(StoredReferenceModes, crc)) &&
        valid_reference_modes(saved_references.modes))
        reference_modes = saved_references.modes;
    // Only migrate when v2 is absent. A corrupt v2 must not resurrect stale v1 tuning.
    else if (reference_error == ESP_ERR_NVS_NOT_FOUND && legacy_reference_error == ESP_OK &&
        legacy_reference_length == sizeof(legacy_references) && legacy_references.version == 1 &&
        legacy_references.crc == esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&legacy_references), offsetof(StoredReferenceModesV1, crc)))
        migrate_reference_modes(legacy_references.modes, reference_modes);
    return true;
}
bool save_settings(const Snapshot& state, const CoggingTable& table) {
    const auto& c = state.config;
    const auto& cal = state.calibration;
    const auto& quality = state.calibration_quality;
    const auto& frictionless = state.frictionless_config;
    const auto& reference_modes = state.reference_modes;
    if (validate(c) || validate_frictionless(frictionless) || !valid_reference_modes(reference_modes) ||
        (cal.valid && !valid_calibration(cal))) return false;
    StoredQuality saved_quality{};
    saved_quality.record.calibration = cal;
    saved_quality.record.encoder_id = encoder_config::calibration_id;
    saved_quality.record.sense_gain = c.sense_gain;
    saved_quality.record.quality = quality;
    if (quality.method != 0 && !quality_matches(saved_quality.record, cal, encoder_config::calibration_id, c.sense_gain)) return false;
    saved_quality.crc = esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&saved_quality), offsetof(StoredQuality, crc));
    const auto& cfg = state.cogging_config;
    SavedCogging cogging{};
    cogging.encoder_id = encoder_config::calibration_id;
    cogging.sense_gain = c.sense_gain;
    cogging.direction = cal.direction;
    cogging.pole_pairs = cal.pole_pairs;
    cogging.electrical_zero = cal.electrical_zero;
    cogging.valid = state.cogging_valid;
    cogging.enabled = cfg.enabled;
    cogging.static_enabled = cfg.static_enabled;
    cogging.mode_mask = cfg.mode_mask;
    cogging.gain = cfg.gain;
    cogging.current_limit = cfg.current_limit;
    if (state.cogging_valid) {
        cogging.table = table;
        cogging.quality = state.cogging_quality;
    }
    if (!cogging.matches(cal, encoder_config::calibration_id, c.sense_gain,
                          quality.method == calibration_quality_method)) return false;
    cogging.crc = esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&cogging), offsetof(SavedCogging, crc));
    nvs_handle_t handle;
    if (nvs_open("smartknob", NVS_READWRITE, &handle) != ESP_OK) return false;
    Stored data{}; data.version = encoder_settings_version(encoder_config::calibration_id);
    data.config = c; data.calibration = cal;
    data.crc = esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&data), offsetof(Stored, crc));
    StoredFrictionless saved_frictionless{1, frictionless, 0};
    saved_frictionless.crc = esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&saved_frictionless), offsetof(StoredFrictionless, crc));
    StoredReferenceModes saved_references{};
    saved_references.version = reference_config_version;
    saved_references.modes = reference_modes;
    saved_references.crc = esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&saved_references), offsetof(StoredReferenceModes, crc));
    // A stale/partially saved sidecar is never trusted: it is bound to the exact
    // encoder, gain and calibration above and independently CRC-protected.
    const bool ok = nvs_set_blob(handle, "reference_v2", &saved_references, sizeof(saved_references)) == ESP_OK &&
        nvs_set_blob(handle, "frictionless_v1", &saved_frictionless, sizeof(saved_frictionless)) == ESP_OK &&
        nvs_set_blob(handle, "cal_quality", &saved_quality, sizeof(saved_quality)) == ESP_OK &&
        nvs_set_blob(handle, "settings_v1", &data, sizeof(data)) == ESP_OK &&
        nvs_set_blob(handle, "cogging_v1", &cogging, sizeof(cogging)) == ESP_OK && nvs_commit(handle) == ESP_OK;
    nvs_close(handle); return ok;
}
}
