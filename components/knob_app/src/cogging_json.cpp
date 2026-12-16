#include "cogging_json.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace knob {
const char* decode_cogging_config(const cJSON* object, CoggingConfig& config) {
    if (!cJSON_IsObject(object)) return "cogging_config_required";
    for (auto* field = object->child; field; field = field->next)
        for (auto* other = field->next; other; other = other->next)
            if (!std::strcmp(field->string, other->string)) return "cogging_duplicate_field";
    const auto* enabled = cJSON_GetObjectItemCaseSensitive(object, "enabled");
    const auto* stationary = cJSON_GetObjectItemCaseSensitive(object, "static_enabled");
    const auto* mask = cJSON_GetObjectItemCaseSensitive(object, "mode_mask");
    const auto* gain = cJSON_GetObjectItemCaseSensitive(object, "gain");
    const auto* limit = cJSON_GetObjectItemCaseSensitive(object, "current_limit");
    if (!cJSON_IsBool(enabled) || !cJSON_IsBool(stationary) || !cJSON_IsNumber(gain) || !cJSON_IsNumber(limit))
        return "cogging_fields_required";
    if (!cJSON_IsNumber(mask) || !(mask->valuedouble >= 0 && mask->valuedouble <= cogging_all_modes) ||
        mask->valueint != mask->valuedouble) return "cogging_mode_mask";
    if (!(gain->valuedouble >= 0 && gain->valuedouble <= 1)) return "cogging_gain_range";
    if (!(limit->valuedouble >= 0 && limit->valuedouble <= cogging_scan_limit)) return "cogging_current_limit";
    config = {cJSON_IsTrue(enabled) != 0, cJSON_IsTrue(stationary) != 0, static_cast<uint32_t>(mask->valueint),
              static_cast<float>(gain->valuedouble), static_cast<float>(limit->valuedouble)};
    return validate_cogging(config);
}

bool encode_cogging_config(cJSON* config, const CoggingConfig& c) {
    auto* object = cJSON_AddObjectToObject(config, "cogging");
    return object && cJSON_AddBoolToObject(object, "enabled", c.enabled) &&
        cJSON_AddBoolToObject(object, "static_enabled", c.static_enabled) &&
        cJSON_AddNumberToObject(object, "mode_mask", c.mode_mask) &&
        cJSON_AddNumberToObject(object, "gain", c.gain) &&
        cJSON_AddNumberToObject(object, "current_limit", c.current_limit);
}

static bool encode_quality(cJSON* object, const CoggingQuality& q) {
    return cJSON_AddNumberToObject(object, "repeatability", q.repeatability) &&
        cJSON_AddNumberToObject(object, "speed_correlation", q.speed_correlation) &&
        cJSON_AddNumberToObject(object, "tracking_rms", q.tracking_rms) &&
        cJSON_AddNumberToObject(object, "peak", q.peak) &&
        cJSON_AddNumberToObject(object, "rms", q.rms) &&
        cJSON_AddItemToObject(object, "speed_rms_off", cJSON_CreateFloatArray(q.speed_rms_off.data(), 2)) &&
        cJSON_AddItemToObject(object, "speed_rms_on", cJSON_CreateFloatArray(q.speed_rms_on.data(), 2));
}

bool encode_cogging_status(cJSON* root, bool valid, bool active, float current,
                           const CoggingQuality& quality, const CoggingReport& r,
                           const CoggingTable* table, unsigned offset) {
    auto* status = cJSON_AddObjectToObject(root, "cogging");
    auto* report = cJSON_AddObjectToObject(root, "cogging_report");
    if (!status || !report || !cJSON_AddBoolToObject(status, "valid", valid) ||
        !cJSON_AddBoolToObject(status, "active", active) ||
        !cJSON_AddNumberToObject(status, "current", current) ||
        !cJSON_AddNumberToObject(status, "points", cogging_points) ||
        !cJSON_AddNumberToObject(status, "unit_a", .0001) || !encode_quality(status, quality)) return false;
    if (table) {
        if (!valid || offset >= cogging_points || !cJSON_AddNumberToObject(status, "offset", offset)) return false;
        auto* values = cJSON_AddArrayToObject(status, "values");
        if (!values) return false;
        for (unsigned i = offset; i < std::min(offset + 64, cogging_points); ++i)
            if (!cJSON_AddItemToArray(values, cJSON_CreateNumber(table->values[i]))) return false;
    }
    return cJSON_AddStringToObject(report, "stage", r.stage) &&
        cJSON_AddStringToObject(report, "error", r.error) &&
        cJSON_AddBoolToObject(report, "busy", r.busy) &&
        cJSON_AddBoolToObject(report, "passed", r.passed) &&
        cJSON_AddBoolToObject(report, "cancelled", r.cancelled) &&
        cJSON_AddNumberToObject(report, "pass", r.pass) &&
        cJSON_AddNumberToObject(report, "passes", CoggingScan::passes) &&
        cJSON_AddNumberToObject(report, "retries", r.retries) &&
        cJSON_AddNumberToObject(report, "resumes", r.resumes) &&
        cJSON_AddNumberToObject(report, "progress", r.progress) &&
        cJSON_AddNumberToObject(report, "elapsed_s", r.elapsed_s) &&
        cJSON_AddNumberToObject(report, "target_speed", r.target_speed) &&
        cJSON_AddNumberToObject(report, "samples", r.samples) &&
        cJSON_AddNumberToObject(report, "rejected", r.rejected) &&
        cJSON_AddNumberToObject(report, "discarded", r.discarded) &&
        cJSON_AddNumberToObject(report, "min_bin_samples", r.min_bin_samples) &&
        encode_quality(report, r.quality);
}
} // namespace knob
