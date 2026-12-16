#pragma once
#include "cogging.hpp"
#include <cstdint>

namespace knob {
// Independent NVS sidecar. Use integer flags so arbitrary flash bytes can
// be validated before they are interpreted as booleans.
struct SavedCogging {
    uint32_t version = 1, encoder_id = 0;
    int32_t direction = 0, pole_pairs = 0;
    float electrical_zero = 0, sense_gain = 0;
    uint32_t valid = 0, enabled = 0, static_enabled = 0, mode_mask = 0;
    float gain = 0, current_limit = 0;
    CoggingQuality quality{};
    CoggingTable table{};
    uint32_t crc = 0;

    CoggingConfig config() const {
        return {enabled == 1, static_enabled == 1, mode_mask, gain, current_limit};
    }
    // The protocol also verifies the blob size and CRC before calling this.
    bool matches(const Calibration& cal, uint32_t encoder, float sense, bool verified) const {
        if (version != 1 || valid > 1 || enabled > valid || static_enabled > 1 ||
            encoder_id != encoder || sense_gain != sense || validate_cogging(config())) return false;
        if (!valid) return true;
        return verified && valid_calibration(cal) && direction == cal.direction &&
            pole_pairs == cal.pole_pairs && electrical_zero == cal.electrical_zero &&
            valid_cogging_map(table, quality);
    }
};
} // namespace knob
