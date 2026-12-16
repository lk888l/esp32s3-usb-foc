#include "cogging_json.hpp"
#include <cassert>
#include <memory>

namespace {
using namespace knob;
using Json = std::unique_ptr<cJSON, decltype(&cJSON_Delete)>;

void check_config() {
    CoggingConfig cfg{true, true, 1u << 16, .8f, .1f}, decoded{};
    Json root(cJSON_CreateObject(), cJSON_Delete);
    assert(encode_cogging_config(root.get(), cfg));
    char* text = cJSON_PrintUnformatted(root.get());
    Json read(cJSON_Parse(text), cJSON_Delete);
    cJSON_free(text);
    auto* object = cJSON_GetObjectItemCaseSensitive(read.get(), "cogging");
    assert(!decode_cogging_config(object, decoded) && decoded == cfg);
    for (const auto* field : {"enabled", "static_enabled", "mode_mask", "current_limit", "gain"}) {
        Json bad(cJSON_Duplicate(object, true), cJSON_Delete);
        cJSON_DeleteItemFromObjectCaseSensitive(bad.get(), field);
        assert(decode_cogging_config(bad.get(), decoded));
        cJSON_AddStringToObject(bad.get(), field, "true");
        assert(decode_cogging_config(bad.get(), decoded));
    }
    for (const double mask : {-1., 0.5, 131072.}) {
        cJSON_SetNumberValue(cJSON_GetObjectItem(object, "mode_mask"), mask);
        assert(decode_cogging_config(object, decoded));
    }
    cJSON_SetNumberValue(cJSON_GetObjectItem(object, "mode_mask"), 1);
    cJSON_SetNumberValue(cJSON_GetObjectItem(object, "gain"), 1.01);
    assert(decode_cogging_config(object, decoded));
    cJSON_SetNumberValue(cJSON_GetObjectItem(object, "gain"), 1);
    cJSON_SetNumberValue(cJSON_GetObjectItem(object, "current_limit"), -.1);
    assert(decode_cogging_config(object, decoded));
    cJSON_SetNumberValue(cJSON_GetObjectItem(object, "current_limit"), .03);
    assert(!decode_cogging_config(object, decoded));
    cJSON_AddBoolToObject(object, "enabled", false);
    assert(decode_cogging_config(object, decoded));
}

void pages() {
    CoggingTable table;
    for (unsigned i = 0; i < cogging_points; ++i) table.values[i] = int(i) - 256;
    for (const unsigned offset : {0u, 64u, 448u, 511u, 512u}) {
        Json root(cJSON_CreateObject(), cJSON_Delete);
        assert(encode_cogging_status(root.get(), true, false, 0, {}, {}, &table, offset) == (offset < 512));
        if (offset >= 512) continue;
        auto* status = cJSON_GetObjectItem(root.get(), "cogging");
        auto* values = cJSON_GetObjectItem(status, "values");
        assert(cJSON_GetObjectItem(status, "offset")->valueint == int(offset));
        assert(cJSON_GetArraySize(values) == (offset == 511 ? 1 : 64));
        for (int j = 0; j < cJSON_GetArraySize(values); ++j)
            assert(cJSON_GetArrayItem(values, j)->valueint == table.values[offset + j]);
    }
    Json root(cJSON_CreateObject(), cJSON_Delete);
    CoggingReport report{};
    report.stage = "resume";
    report.busy = true;
    report.resumes = 3;
    report.retries = 1;
    assert(encode_cogging_status(root.get(), false, false, 0, {}, report, nullptr, 0));
    assert(!cJSON_GetObjectItem(cJSON_GetObjectItem(root.get(), "cogging"), "values"));
    auto* status = cJSON_GetObjectItem(root.get(), "cogging_report");
    assert(cJSON_IsTrue(cJSON_GetObjectItem(status, "busy")));
    assert(cJSON_GetObjectItem(status, "resumes")->valueint == 3);
    assert(cJSON_GetObjectItem(status, "retries")->valueint == 1);
}
} // namespace
int main() {
    check_config();
    pages();
}
