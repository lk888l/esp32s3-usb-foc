#pragma once
#include "sdkconfig.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include <cstdint>

namespace knob {
struct BusVoltageSample {
    static constexpr int64_t max_age_us = 100000;
    float volts = 0;
    int raw = 0;
    int millivolts = 0;
    int64_t timestamp_us = 0;
    esp_err_t error = ESP_ERR_NOT_FINISHED;
    bool valid = false;
    uint32_t comparisons = 0, raw_steps = 0, filtered_steps = 0;
    constexpr bool usable(int64_t now_us) const {
        return valid && error == ESP_OK && timestamp_us > 0 && now_us >= timestamp_us &&
            now_us - timestamp_us <= max_age_us;
    }
};

// Own this adapter from one core-0 task. ADC2 uses its RTC oneshot controller;
// ADC1's PWM-synchronous digital controller and DMA pattern remain untouched.
// read() polls the ADC, so it must never run in the motor task or an ISR.
class BusVoltageMonitor {
public:
#if CONFIG_KNOB_BUS_VOLTAGE_SENSE
    static constexpr bool enabled = true;
    static constexpr float divider_ratio = CONFIG_KNOB_BUS_DIVIDER_MILLI * 0.001f;
#else
    static constexpr bool enabled = false;
    static constexpr float divider_ratio = 11.0f;
#endif
    static constexpr int gpio = 11; // ADC2_CH0; H1-10 divided bus, never VM directly.
    static constexpr uint32_t sample_period_us = 2000;

    BusVoltageMonitor() = default;
    ~BusVoltageMonitor() { shutdown(); }
    BusVoltageMonitor(const BusVoltageMonitor&) = delete;
    BusVoltageMonitor& operator=(const BusVoltageMonitor&) = delete;

    esp_err_t initialize();
    BusVoltageSample read();
    void shutdown();

private:
    adc_oneshot_unit_handle_t adc_ = nullptr;
    adc_cali_handle_t calibration_ = nullptr;
    esp_err_t initialization_error_ = ESP_ERR_NOT_FINISHED;
};

// Run only in the ADC2 worker. A single in-range spike otherwise changes
// PWM normalization, the observer input and the holding torque together.
// Keep the chosen sample's actual timestamp, ADC code and calibrated volts.
// Invalid conversions always propagate immediately and break the window.
class BusVoltageMedian {
public:
    BusVoltageSample push(const BusVoltageSample& next) {
        if (!next.usable(next.timestamp_us)) {
            older_ = last_ = {};
            return report(next);
        }
        BusVoltageSample selected = next;
        const auto dt = next.timestamp_us - last_.timestamp_us;
        if (last_.valid && dt > 0 && dt <= 2 * BusVoltageMonitor::sample_period_us) {
            if (older_.valid && next.timestamp_us - older_.timestamp_us <= 3 * BusVoltageMonitor::sample_period_us) {
                if (next.raw > last_.raw && next.raw > older_.raw)
                    selected = last_.raw >= older_.raw ? last_ : older_;
                else if (next.raw < last_.raw && next.raw < older_.raw)
                    selected = last_.raw <= older_.raw ? last_ : older_;
            }
            ++comparisons_;
            raw_steps_ += step(next.volts - last_.volts);
            filtered_steps_ += step(selected.volts - previous_);
            older_ = last_;
        } else {
            older_ = {};
        }
        last_ = next;
        previous_ = selected.volts;
        return report(selected);
    }
private:
    BusVoltageSample older_{}, last_{};
    float previous_ = 0;
    uint32_t comparisons_ = 0, raw_steps_ = 0, filtered_steps_ = 0;
    static bool step(float delta) { return delta > .3f || delta < -.3f; }
    BusVoltageSample report(BusVoltageSample sample) const {
        sample.comparisons = comparisons_;
        sample.raw_steps = raw_steps_;
        sample.filtered_steps = filtered_steps_;
        return sample;
    }
};
}
