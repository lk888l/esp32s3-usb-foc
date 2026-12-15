#include "touchpad_gesture.hpp"
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <limits>

namespace {
using knob::usb::TouchpadFrame;
using Gesture = knob::usb::TouchpadGesture;
using Time = std::int64_t;
constexpr Time period = Gesture::frame_period_us;
static_assert(period == 8'000);

TouchpadFrame offer(Gesture& g, Time t) {
    const auto frame = g.next_frame(t);
    assert(frame);
    return *frame;
}
TouchpadFrame deliver(Gesture& g, Time t) {
    const auto frame = offer(g, t);
    g.acknowledge(frame, t);
    return frame;
}

void noise_slow_travel_and_idle() {
    Gesture g;
    Time t = 0;
    for (int i = 0; i < 1000; ++i, t += 1000) {
        g.add_delta(i % 2 ? -1 : 1, t);
        assert(!g.next_frame(t));
    }
    g.add_delta(Gesture::start_units - 1, t);
    assert(!g.next_frame(t));
    t += Gesture::idle_us; // no intervening poll: the old partial start must still expire
    for (int i = 1; i < Gesture::start_units; ++i, t += 3 * period) {
        g.add_delta(1, t);
        assert(!g.next_frame(t));
    }
    g.add_delta(1, t);
    const auto anchor = deliver(g, t);
    assert(anchor.down);
    int y = anchor.y + Gesture::start_units;
    // One unit every 40 ms: unchanged frames between real moves, no repeated touchdowns.
    for (int i = 1; i <= 30; ++i) {
        assert(!g.next_frame(t + period - 1));
        t += period;
        const int delta = i % 5 == 0 ? 1 : 0;
        g.add_delta(delta, t);
        y += delta;
        const auto frame = deliver(g, t);
        assert(frame.down && frame.y == y);
    }
    const Time idle_at = t + Gesture::idle_us;
    for (t += period; t < idle_at; t += period) {
        g.add_delta(0, t);
        const auto frame = deliver(g, t);
        assert(frame.down && frame.y == y);
    }
    // New input on the very poll that observes idle cannot revive the old contact.
    g.add_delta(-Gesture::start_units, idle_at);
    const auto up = deliver(g, idle_at);
    assert(!up.down && up.y == y);
    assert(!g.next_frame(idle_at + period));
}

void reversal_and_short_retries() {
    Gesture g;
    g.add_delta(Gesture::start_units, 0);
    const auto rejected = offer(g, 0);
    Time t = 1000;
    const auto anchor = deliver(g, t);
    assert(anchor == rejected && anchor.down);
    // Immediate reversal: show the qualifying travel, then reverse in place to the true net Y.
    g.add_delta(-Gesture::start_units - 10, t + 1);
    const auto first = deliver(g, t += period);
    assert(first.down && first.y == anchor.y + Gesture::start_units);
    const auto reverse = deliver(g, t += period);
    assert(reverse.down && reverse.y == anchor.y - 10);

    g.add_delta(60, t += period);
    const auto missed = offer(g, t);
    assert(missed.down && missed.y == reverse.y + 60);
    assert(offer(g, t + 1) == missed);
    g.add_delta(-90, t + 2); // nothing was submitted; net -30 from the last delivered position
    const auto actual = deliver(g, t + 3);
    assert(actual.down && actual.y == reverse.y - 30);
    assert(!g.next_frame(t + period)); // cadence follows actual submission, not the failed attempt
    assert(deliver(g, t + 3 + period) == actual);
}

void many_turns(int sign) {
    Gesture g;
    bool down = false;
    int last_y = 0, strokes = 0, edge_ups = 0, traveled = 0;
    auto poll = [&](Time t) {
        const auto f = g.next_frame(t);
        if (!f) return;
        assert(f->y >= Gesture::low_y && f->y <= Gesture::high_y && f->y <= 4095);
        if (!down) {
            assert(f->down);
            assert(sign > 0 ? (f->y > 0 && f->y < 512) : (f->y > 4095 - 512 && f->y < 4095));
            ++strokes;
        } else if (f->down) {
            const int dy = (f->y - last_y) * sign;
            assert(dy >= 0 && dy <= Gesture::max_step);
            traveled += dy;
        } else {
            assert(f->y == last_y);
            if (last_y == (sign > 0 ? Gesture::high_y : Gesture::low_y)) ++edge_ups;
        }
        last_y = f->y;
        down = f->down;
        g.acknowledge(*f, t);
        assert(!g.next_frame(t)); // also separates edge UP from the next DOWN
    };
    constexpr int distance = 12 * 4320;
    Time t = 0;
    for (int fed = 0; fed < distance; t += period) {
        const int delta = std::min(61, distance - fed); // usually does not land exactly on an edge
        g.add_delta(sign * delta, t);
        fed += delta;
        poll(t);
    }
    const Time end = t + Gesture::idle_us;
    for (; t <= end; t += period) poll(t);
    assert(!down && edge_ups > 10 && strokes == edge_ups + 1 && traveled == distance);
}

void edge_retry_and_small_remainder() {
    Gesture g;
    Time t = 0;
    g.add_delta(Gesture::start_units, t);
    deliver(g, t);
    auto f = deliver(g, t += period);
    while (f.y < Gesture::high_y) {
        const int step = std::min(Gesture::max_step, Gesture::high_y - f.y);
        g.add_delta(step, t += period);
        const int expected = f.y + step;
        f = deliver(g, t);
        assert(f.down && f.y == expected);
    }
    g.add_delta(1, t += period);
    const auto up = offer(g, t);
    assert(!up.down && up.y == f.y);
    // UP was rejected. The fingers may still move inward without rebasing or jumping.
    g.add_delta(-5, ++t);
    f = deliver(g, t);
    assert(f.down && f.y == Gesture::high_y - 4);
    g.add_delta(5, t += period);
    f = deliver(g, t);
    assert(f.down && f.y == Gesture::high_y);
    assert(deliver(g, t += period) == up);
    for (int i = 0; i < 20; ++i) assert(!g.next_frame(t += period)); // one extra unit is not a tap
}

void bounded_congestion(int sign) {
    Gesture g;
    for (int i = 0; i < 100; ++i)
        g.add_delta(sign > 0 ? std::numeric_limits<std::int16_t>::max() : std::numeric_limits<std::int16_t>::min(), i);
    auto last = deliver(g, 100);
    int moved = 0;
    for (Time t = 100 + period; moved < Gesture::max_pending; t += period) {
        const auto frame = deliver(g, t);
        const int dy = (frame.y - last.y) * sign;
        assert(frame.down && dy > 0 && dy <= Gesture::max_step);
        moved += dy;
        last = frame;
        if (moved == Gesture::max_pending) assert(deliver(g, t + period) == last);
    }
    assert(moved == Gesture::max_pending);
}

void stalled_delivery() {
    Gesture g;
    g.add_delta(Gesture::start_units, 0);
    assert(offer(g, 0).down); // first DOWN rejected, so the host is still up
    Time t = Gesture::stall_us;
    g.add_delta(-1, t); // a reversal must not hide the timeout by dropping below threshold
    g.add_delta(1, ++t);
    assert(!g.next_frame(t));

    g.add_delta(-Gesture::start_units, ++t);
    const auto anchor = deliver(g, t);
    const auto last = deliver(g, t += period);
    assert(last.down && last.y == anchor.y - Gesture::start_units);
    const Time stalled_at = t + Gesture::stall_us;
    for (t += period; t < stalled_at; t += period) {
        g.add_delta(-70, t);
        const auto missed = offer(g, t);
        assert(missed.down && missed.y < last.y); // no success despite continuing encoder travel
    }
    const auto up = offer(g, t);
    assert(!up.down && up.y == last.y);
    g.add_delta(-400, t += Gesture::stall_us);
    assert(deliver(g, t) == up);
    assert(!g.next_frame(t + period));
}

void late_edge_retry() {
    Gesture g;
    Time t = 0;
    g.add_delta(2 * Gesture::max_step, t);
    deliver(g, t);
    deliver(g, t += period);
    deliver(g, t += period);
    g.add_delta(-Gesture::max_pending, t);
    // Intermittent success: reach the near edge and lift, but the remaining
    // travel is now too old to guarantee even one MOVE on another stroke.
    for (int i = 0; i < 4; ++i) {
        const auto rejected = offer(g, t + period);
        const auto frame = deliver(g, t += 3 * period);
        assert(frame == rejected);
        if (i < 3) assert(frame.down);
        else assert(!frame.down && frame.y == Gesture::low_y);
    }
    assert(!g.next_frame(t + period));
}

void cancel_and_detach() {
    Gesture g;
    g.add_delta(Gesture::start_units, 0);
    assert(offer(g, 0).down);
    g.cancel();
    assert(!g.next_frame(0)); // never send UP for an undelivered DOWN
    g.add_delta(-Gesture::start_units, 1);
    auto anchor = deliver(g, 1);
    assert(anchor.down && anchor.y > 2048);
    Time t = 1 + period;
    assert(offer(g, t).y != anchor.y); // unsent move
    g.cancel();
    const auto up = offer(g, t);
    assert(!up.down && up.y == anchor.y);
    for (int i = 0; i < 10; ++i) {
        g.add_delta(300, t += period);
        g.cancel(); // still disabled; retain only the owed UP, not its rejected moves
        assert(offer(g, t) == up);
    }
    assert(deliver(g, t) == up);
    assert(!g.next_frame(t += period));
    g.add_delta(1, t);
    assert(!g.next_frame(t));
    g.add_delta(Gesture::start_units - 1, t);
    anchor = deliver(g, t);
    assert(anchor.down && anchor.y < 2048);

    g.cancel();
    assert(!offer(g, t + period).down);
    g.forget_host_contacts(); // host detached with UP still owed
    assert(!g.next_frame(0));
    g.add_delta(-1, 0);
    assert(!g.next_frame(0));
    g.add_delta(1 - Gesture::start_units, 0);
    const auto fresh = deliver(g, 0);
    assert(fresh.down && fresh.y > 2048);
}
}

int main() {
    noise_slow_travel_and_idle();
    reversal_and_short_retries();
    for (int sign : {-1, 1}) {
        many_turns(sign);
        bounded_congestion(sign);
    }
    edge_retry_and_small_remainder();
    stalled_delivery();
    late_edge_retry();
    cancel_and_detach();
}
