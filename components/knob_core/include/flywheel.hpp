#pragma once
#include "current_observer.hpp"

namespace knob {

// This envelope belongs to mode 16 on the verified seven-pole-pair 22008.
// It limits mechanical assistance, never the voltage needed to track zero Iq.
enum class FlywheelLimit { none, speed, voltage, current, observer };
struct FlywheelLimits {
    float max_hold_speed = 0;
    float scale = 1;
    FlywheelLimit reason = FlywheelLimit::none;
    bool coasting = false;
    bool freeze = false;
};

struct FlywheelFeedback {
    float velocity, fast_velocity;       // mechanical rad/s
    float voltage_limit;                 // measured bus, existing PWM circle
    Dq voltage;                          // last applied command, V
    float tracking_error;                // last target minus measured Iq, A
    float capacity;                      // current limiter's available Iq, A
    bool current_limited, observer_valid;
};

class FlywheelEnvelope {
public:
    static constexpr float maximum_speed = 100;
    static constexpr float fade_band = 10;
    static constexpr float resume_s = .030f;
    static constexpr float fade_in_s = .050f;
    static constexpr float electrical_per_mechanical = 7;
    static KNOB_IRAM float capacity(float voltage_limit);
    void reset() { *this = {}; }
    // Call only on accepted control ticks. A real stop or mode change clears
    // this history. A live gain edit must not clear a speed or voltage pause.
    KNOB_IRAM FlywheelLimits step(const FlywheelFeedback& feedback, float reference, float dt);
    KNOB_IRAM float apply(float request, float limit) const;
private:
    FlywheelLimits limits_{};
    float over_s_ = 0, quiet_s_ = 0, starved_s_ = 0, tracking_error_ = 0;
    bool initialized_ = false;
};

} // namespace knob
