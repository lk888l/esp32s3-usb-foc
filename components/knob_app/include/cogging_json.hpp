#pragma once
#include "cJSON.h"
#include "cogging.hpp"

namespace knob {
const char* decode_cogging_config(const cJSON* object, CoggingConfig& config);
bool encode_cogging_config(cJSON* config, const CoggingConfig& c);
bool encode_cogging_status(cJSON* root, bool valid, bool active, float current,
                           const CoggingQuality& quality, const CoggingReport& report,
                           const CoggingTable* table, unsigned offset);
} // namespace knob
