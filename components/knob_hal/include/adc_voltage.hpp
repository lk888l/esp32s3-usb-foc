#pragma once
#include <array>
#include <cmath>
#include <cstdint>

namespace knob {

using AdcVoltageLut = std::array<int32_t, 4096>;

// Evaluate the factory reference and error polynomial before quantizing. IDF's
// integer-mV API truncates both the input and each correction term; converting
// its result to microvolts cannot recover the lost (sometimes reversed) steps.
struct AdcVoltageCurve {
    uint32_t reference_raw = 0, reference_mv = 0;
    std::array<double, 5> error_coefficients{}; // Signed coefficients, ascending powers of mV.

    // Startup only, with the bridge disabled. On failure the partially built
    // table must not be used. Reject a bad curve rather than clamp/flatten it.
    bool build(AdcVoltageLut& microvolts) const {
        if (!reference_raw || reference_raw >= microvolts.size() ||
            !reference_mv || reference_mv > 5000) return false;
        for (double coefficient : error_coefficients)
            if (!std::isfinite(coefficient)) return false;
        int32_t previous = -1;
        for (unsigned raw = 0; raw < microvolts.size(); ++raw) {
            const double first_mv = static_cast<double>(raw) * reference_mv / reference_raw;
            double error_mv = 0;
            for (unsigned i = error_coefficients.size(); i > 0; --i)
                error_mv = error_mv * first_mv + error_coefficients[i - 1];
            // Preserve the SDK's explicit zero-code endpoint convention.
            const double uv = raw ? (first_mv - error_mv) * 1000.0 : 0.0;
            if (!std::isfinite(uv) || uv < 0 || uv > 5000000) return false;
            const int32_t value = static_cast<int32_t>(std::lround(uv));
            if (value <= previous) return false;
            microvolts[raw] = previous = value;
        }
        return true;
    }
};

} // namespace knob
