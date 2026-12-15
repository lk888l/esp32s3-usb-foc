#pragma once
#include <algorithm>
#include <cstdint>
#include <optional>

namespace knob::usb {
// Both contact IDs have this tip state and Y. The packet builder supplies their
// distinct, fixed X positions and encodes both IDs even on the liftoff frame.
struct TouchpadFrame {
    bool down;
    std::uint16_t y;
    bool operator==(const TouchpadFrame&) const = default;
};

// Single worker, nonnegative monotonic microseconds. For fresh, enabled input:
//   const auto delta = tracker.pending();       // WheelTracker at multiplier 120
//   gesture.add_delta(delta, now_us);
//   tracker.sent(delta);                       // transfer ownership exactly once
// Poll every worker tick with a writable endpoint, even with zero/disabled input:
//   if (auto f = gesture.next_frame(now_us); f && submit(*f))
//       gesture.acknowledge(*f, now_us);
// On rejection, do not acknowledge or cache the frame; poll again. On stale
// input, disable, fault, gain/mode change or a long transport stall, call
// tracker.reset() and gesture.cancel(). Do not hand off samples queued during
// the outage on recovery. Flush any owed UP before switching reports.
class TouchpadGesture {
public:
    static constexpr std::int64_t frame_period_us = 8'000;
    static constexpr std::int64_t idle_us = 120'000;
    static constexpr std::int64_t stall_us = 4 * frame_period_us;
    // 1 tracker unit = +1 logical Y: 4320 units/turn at 1x is ~67.5 mm/turn.
    static constexpr int start_units = 96;       // ~1.5 mm of net travel, not path length
    static constexpr int max_step = 256;         // ~4 mm per report
    static constexpr int max_pending = 3 * max_step; // room for edge UP and new DOWN, not a long backlog
    static constexpr int low_y = 128, high_y = 4095 - low_y; // stay ~2 mm inside the pad
    static constexpr int anchor_inset = 128;     // another ~2 mm of room for an early reversal

    void add_delta(std::int16_t delta, std::int64_t now_us) {
        expire(now_us); // A fresh sample must not revive stale or undelivered travel.
        if (!delta || state_ == State::lifting) return;
        last_motion_us_ = now_us;
        pending_ = bound_pending(pending_ + delta);
        if (state_ == State::up) update_arming(now_us);
    }

    [[nodiscard]] std::optional<TouchpadFrame> next_frame(std::int64_t now_us) {
        expire(now_us);
        if (state_ == State::lifting) return TouchpadFrame{false, y_}; // urgent UP may preempt cadence
        if (last_submit_us_ >= 0 && now_us - last_submit_us_ < frame_period_us) return std::nullopt;

        if (state_ == State::up) {
            if (armed_since_us_ < 0) return std::nullopt;
            const int anchor = pending_ > 0 ? low_y + anchor_inset : high_y - anchor_inset;
            return TouchpadFrame{true, static_cast<std::uint16_t>(anchor)};
        }
        // Once DOWN is delivered, show the measured travel that qualified it
        // even if the knob immediately reverses. Otherwise it could look like a tap.
        const int step = std::clamp(pending_, launch_step_ > 0 ? launch_step_ : -max_step,
                                    launch_step_ < 0 ? launch_step_ : max_step);
        const auto y = static_cast<std::uint16_t>(std::clamp(y_ + step, low_y, high_y));
        if (step != 0 && y == y_) return TouchpadFrame{false, y_}; // outward at a delivered edge
        return TouchpadFrame{true, y}; // includes stationary keepalive
    }

    // Call once, synchronously after successful submit of this exact proposal,
    // before any other call. Only delivered coordinates count as host travel.
    int acknowledge(TouchpadFrame frame, std::int64_t now_us) {
        last_submit_us_ = now_us;
        if (!frame.down) {
            state_ = State::up;
            update_arming(now_us); // edge UP retains only the unreported remainder; cancel retains none
            return 0;
        }
        const int travel = state_ == State::down ? static_cast<int>(frame.y) - y_ : 0;
        if (state_ == State::up) {
            launch_step_ = pending_ > 0 ? start_units : -start_units;
            armed_since_us_ = -1;
        } else {
            pending_ = bound_pending(pending_ - travel);
            launch_step_ = 0;
        }
        y_ = frame.y;
        state_ = State::down;
        return travel;
    }

    // Idempotent. Ignore travel while the old host still needs its UP. Keep
    // polling/submitting that UP even while disabled or after a failed submit.
    void cancel() {
        pending_ = launch_step_ = 0;
        last_motion_us_ = armed_since_us_ = -1;
        if (state_ != State::up) state_ = State::lifting;
    }

    // Detach/reset of the host contact state ONLY. Busy/suspended/disabled is
    // not a detach: cancel instead, so the same host eventually receives UP.
    void forget_host_contacts() { *this = TouchpadGesture{}; }

private:
    enum class State { up, down, lifting };
    static int bound_pending(int units) { return std::clamp(units, -max_pending, max_pending); }
    void expire(std::int64_t now_us) {
        // A slowly accumulating subthreshold start is not a stalled submission.
        const auto waiting_since = state_ == State::down ? last_submit_us_ : armed_since_us_;
        // Don't rebase on an old edge remainder so late that DOWN could time out
        // before its first MOVE. Reserve one retry window for that MOVE.
        const auto idle_limit = armed_since_us_ >= 0 ? idle_us - stall_us : idle_us;
        if ((waiting_since >= 0 && now_us - waiting_since >= stall_us) ||
            (last_motion_us_ >= 0 && now_us - last_motion_us_ >= idle_limit)) cancel();
    }
    void update_arming(std::int64_t now_us) {
        if (pending_ > -start_units && pending_ < start_units) armed_since_us_ = -1;
        else if (armed_since_us_ < 0) armed_since_us_ = now_us;
    }

    State state_ = State::up;
    std::uint16_t y_ = 0; // last delivered DOWN, never a proposed coordinate
    int pending_ = 0, launch_step_ = 0;
    std::int64_t last_motion_us_ = -1, armed_since_us_ = -1, last_submit_us_ = -1;
};
}
