#include "adc_voltage.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

using namespace knob;

namespace {
// Regression fixture from ESP-IDF 5.5.6, esp32s3/curve_fitting_coefficients.c
// (Espressif Systems, Apache-2.0), ADC1 / 12 dB. Production reads these from
// the SDK itself. Reference 986 reproduces the observed 1914 -> 1915 reversal.
constexpr uint64_t numerator[] = {644403418269478, 644334888647536, 1297891447611, 70769718, 13515};
constexpr uint64_t denominator[] = {1000000000000000, 10000000000000000, 10000000000000000,
    1000000000000000, 1000000000000000};
constexpr int sign[] = {-1, -1, 1, -1, 1};

AdcVoltageCurve factory_curve(uint32_t reference = 986) {
    AdcVoltageCurve curve;
    curve.reference_raw = reference;
    curve.reference_mv = 850;
    for (unsigned i = 0; i < 5; ++i)
        curve.error_coefficients[i] = static_cast<double>(numerator[i]) / denominator[i] * sign[i];
    return curve;
}

int legacy_millivolts(unsigned raw, uint32_t reference = 986) {
    const uint64_t first = static_cast<uint64_t>(raw) * (65536U * 850U / reference) / 65536U;
    if (!first) return 0;
    int error = 0;
    uint64_t power = 1;
    for (unsigned i = 0; i < 5; ++i) {
        error += static_cast<int>(power * numerator[i] / denominator[i]) * sign[i];
        power *= first;
    }
    return static_cast<int>(first) - error;
}

long double reference_microvolts(unsigned raw, uint32_t reference) {
    if (!raw) return 0;
    const long double first = static_cast<long double>(raw) * 850 / reference;
    long double error = 0, power = 1;
    for (unsigned i = 0; i < 5; ++i) {
        error += power * numerator[i] / denominator[i] * sign[i];
        power *= first;
    }
    return (first - error) * 1000;
}
}

int main() {
    AdcVoltageLut uv{};
    auto curve = factory_curve();
    assert(curve.build(uv));
    assert(legacy_millivolts(1914) == 1621);
    assert(legacy_millivolts(1915) == 1620);
    assert(uv[1915] > uv[1914]);
    assert(uv[1915] - uv[1914] < 1000);
    assert(uv[1915] % 1000 != 0); // Not the old integer-mV result multiplied by 1000.

    // Entire 12-bit code range, including both rails, over the S3 ADC1 atten3
    // reference range (900 + an 8-bit eFuse field). No flattening or saturation.
    for (uint32_t reference = 900; reference <= 1155; ++reference) {
        assert(factory_curve(reference).build(uv));
        assert(uv.front() == 0 && uv.back() < 5000000);
        for (unsigned raw = 0; raw < uv.size(); ++raw) {
            assert(!raw || uv[raw] > uv[raw - 1]);
            assert(std::abs(uv[raw] - reference_microvolts(raw, reference)) <= .500001L);
            // Compare only where the SDK's intermediate integer products fit.
            // Above this region its quadratic term can also overflow uint64_t.
            if (raw <= 3000)
                assert(std::abs(uv[raw] - legacy_millivolts(raw, reference) * 1000) < 6000);
        }
    }

    assert(legacy_millivolts(4095, 900) == 5090); // SDK quadratic-product overflow.
    assert(factory_curve(900).build(uv));
    assert(uv[4095] == 3246233); // Evaluate before quantizing, no integer overflow.

    assert(curve.build(uv));
    // Match the actual task and ISR arithmetic, with distinct phase offsets
    // and every acquired pair. Neither path may keep the old mV scale.
    constexpr std::array<float, 3> zero{1.630514f, 1.630176f, 1.628305f};
    constexpr float gain = .15f;
    for (unsigned first = 0; first < 3; ++first) {
        const unsigned second = (first + 1) % 3;
        for (int raw = 1400; raw <= 2400; ++raw) {
            const int other = 3800 - raw;
            const int32_t a = uv[raw] - std::lround(zero[first] * 1000000);
            const int32_t b = uv[other] - std::lround(zero[second] * 1000000);
            const float task_a = (uv[raw] * .000001f - zero[first]) / gain;
            const float task_b = (uv[other] * .000001f - zero[second]) / gain;
            assert(std::abs(task_a - a * .000001f / gain) < .000005f);
            assert(std::abs(task_b - b * .000001f / gain) < .000005f);
            const int32_t isr_peak = std::max({std::abs(a), std::abs(b), std::abs(a + b)});
            const float task_peak = std::max({std::abs(task_a), std::abs(task_b), std::abs(task_a + task_b)});
            assert(std::abs(task_peak - isr_peak * .000001f / gain) < .00001f);
            for (float limit : {.25f, .8f, 1.2f}) {
                if (std::abs(task_peak - limit) < .00002f) continue; // Float/rounded-offset boundary.
                assert((task_peak >= limit) == (isr_peak >= std::ceil(gain * limit * 1000000)));
            }
        }
    }

    for (uint32_t reference : {0U, 4096U, std::numeric_limits<uint32_t>::max()}) {
        auto bad = curve; bad.reference_raw = reference;
        assert(!bad.build(uv));
    }
    for (uint32_t voltage : {0U, 5001U, std::numeric_limits<uint32_t>::max()}) {
        auto bad = curve; bad.reference_mv = voltage;
        assert(!bad.build(uv));
    }
    for (unsigned i = 0; i < 5; ++i) {
        for (double value : {std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity()}) {
            auto bad = curve; bad.error_coefficients[i] = value;
            assert(!bad.build(uv));
        }
    }
    auto bad = curve;
    bad.error_coefficients = {0, 1, 0, 0, 0}; // Flat curve, not silently accepted.
    assert(!bad.build(uv));
    bad.error_coefficients = {0, 2, 0, 0, 0}; // Reversed/negative voltage.
    assert(!bad.build(uv));
    bad.error_coefficients = {0, 0, 0, 0, 1e300}; // Overflow during evaluation.
    assert(!bad.build(uv));
    bad.reference_raw = 1; bad.error_coefficients = {}; // Outside LUT voltage range.
    assert(!bad.build(uv));
    std::cout << "Factory ADC curve precision, monotonicity and current-scale tests passed\n";
}
