#pragma once
#include "control.hpp"
#include <array>
#include <cstdint>

namespace knob {

// The 20k65 profile supplies three known TEZ latch values per burst.
// before drives the carrier ending at the first measurement, pair drives
// the one between measurements (and the next), tail follows the DMA flush.
struct CarrierCompare {
    uint16_t a, b, c;
};
struct CurrentFrame {
    uint32_t midpoint_us, latch;
    uint16_t skew_us;
    uint8_t phase[2];
    float amps[2];
    float bus, omega_e;
    ParkFrame rotor;
    CarrierCompare before, pair, tail;
};

enum class ObserverMode : uint8_t { raw, shadow, ekf, ekf_ff };
enum class ObserverResult : uint8_t { off, seed, tracked, gap, mismatch, invalid, single_phase };

// Optional 22008 setpoint path. Separate from the observer so an innovation
// rejection cannot remove/reapply the winding voltage during a steady hold.
class WindingFeedforward {
public:
    static constexpr float ohms = 8.3f;
    // Keep a little voltage for damping even at full spring force. A
    // smaller configured limit still takes precedence on both paths.
    static KNOB_IRAM DetentResponse response(float strength, float width, float limit, float voltage,
            float speed, float fast, float damping_velocity, float reversal_speed) {
        const float capacity = voltage > 0 ? voltage / ohms : 0;
        const float ceiling = .96f * capacity;
        auto r = winding_detent_response(strength, ceiling < limit ? ceiling : limit, speed, fast,
                                         damping_velocity, reversal_speed, width);
        if (.90f * capacity < r.spring_limit) r.spring_limit = .90f * capacity;
        return r;
    }
    void reset() { *this = {}; }
    // A live haptic edit invalidates the past current commands, but the
    // motor did not stop. Recharging the slow EMF term on top of the PI's
    // transferred bias would accelerate a spinning rotor even at zero Iq.
    void reset_targets() {
        t1_ = t2_ = t3_ = edge1_ = edge2_ = {};
        mean_q_ = transient_q_ = 0;
    }
    KNOB_IRAM Dq step(Dq target, float kp, bool tracked = true);
    KNOB_IRAM float back_emf(float omega_e, float dt, bool flywheel = false);
    float emf_release() const { return emf_release_; }
    // Transient q-axis feedback for the next haptic update, before
    // converting to mechanical sign. Never added to the current setpoint.
    KNOB_IRAM float reversal_damping() const;
private:
    Dq t1_{}, t2_{}, t3_{};
    float emf_ = 0, emf_release_ = 0;
    float mean_q_ = 0, transient_q_ = 0, fast_emf_ = 0;
    Dq edge1_{}, edge2_{};
};

struct CurrentEstimate {
    Dq dq{};
    float alpha = 0, beta = 0;
    float resistance = 0;
    std::array<float, 2> residual{};
    float common_a = 0;
    std::array<float, 2> disturbance_v{};
    ObserverResult result = ObserverResult::off;
    bool downweighted = false, quiet_mismatch = false;
    bool valid() const { return result == ObserverResult::tracked || result == ObserverResult::single_phase; }
    std::array<float, 3> currents() const {
        const float b = -.5f * alpha + .8660254038f * beta;
        return {alpha, b, -alpha - b};
    }
};

// Gain scheduling outside the EKF. The current request never becomes
// an observation. Raw measurements still drive protection and foldback.
class LowDriveFeedback {
public:
    void reset() { *this = {}; }
    struct Result { float gain; bool zero = false; };
    KNOB_IRAM Result step(const CurrentEstimate& estimate, float kp,
        Dq target, Dq measured, float capacity, float omega_e);
private:
    uint8_t low_frames_ = 0, remaining_ = 0;
};

// A rejected pair is followed by a seed and the first correction. Limit
// the proportional term across those three ticks even outside a quiet
// hold. The long, stricter hold bound and its zero request take priority.
class CurrentFeedback {
public:
    using Result = LowDriveFeedback::Result;
    void reset() { *this = {}; }
    KNOB_IRAM Result step(const CurrentEstimate& estimate, float kp, Dq target, Dq measured,
        float capacity, float omega_e, bool fixed_axis = false);
private:
    LowDriveFeedback hold_;
    uint8_t remaining_ = 0;
};

// Three-state extended Kalman filter for the 22008 on the 20 kHz bridge.
// State at the second ADC time: [i_alpha, i_beta, effective phase R].
// External encoder angle and speed are inputs. No command/target is a
// measurement, and the inferred third phase is never a third update.
class CurrentObserver {
public:
    static constexpr float nominal_resistance = 8.9f;  // ohms, includes driver
    static constexpr float inductance = .0012f;       // H, isotropic approximation
    static constexpr float flux = .0064f;             // V s per electrical radian
    static constexpr float flywheel_speed_limit = 840.f; // electrical rad/s
    static constexpr float min_resistance = 7.2f, max_resistance = 10.8f;
    static constexpr unsigned half_period = 2000;
    KNOB_IRAM void reset();
    KNOB_IRAM void set_noise(const std::array<float, 3>& sigma);
    KNOB_IRAM CurrentEstimate step(const CurrentFrame& frame, bool flywheel = false);

private:
    struct Covariance {
        float aa, ab, bb, ar, br, rr;
    };
    struct Vector { float a, b; };
    enum class Update : uint8_t { accepted, outlier, invalid };
    KNOB_IRAM void seed(const CurrentFrame& frame);
    KNOB_IRAM float reseed_limit(const CurrentFrame& frame) const;
    KNOB_IRAM void reject_weak(const CurrentFrame& frame, CurrentEstimate& estimate);
    KNOB_IRAM void remember(const CurrentFrame& frame);
    KNOB_IRAM void predict(CarrierCompare pwm, float bus, Vector emf, float b,
                           float process_noise, bool learn, bool burst,
                           float previous_angle = 0, float angle_step = 0);
    KNOB_IRAM Update correct(uint8_t phase, float amps, float& innovation, bool& downweighted);
    KNOB_IRAM void observe_residuals(const CurrentFrame& frame, const std::array<float, 2>& residual,
                                     float excitation);
    KNOB_IRAM bool healthy() const;
    float alpha_ = 0, beta_ = 0, resistance_ = nominal_resistance;
    Covariance p_{};
    std::array<float, 3> variance_{.000256f, .000361f, .000676f};
    // Bounded residual observers. Only accepted measurements contribute.
    float common_a_ = 0, common_sum_ = 0;
    uint8_t coverage_ = 0;
    Vector disturbance_{};
    CarrierCompare pair_{}, tail_{};
    float bus_ = 0;
    uint32_t last_us_ = 0, latch_ = 0;
    bool ready_ = false, previous_pair_good_ = false, pending_weak_ = false;
};
}
