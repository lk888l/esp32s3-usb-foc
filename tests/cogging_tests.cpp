#include "cogging.hpp"
#include "cogging_settings.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace {
using namespace knob;
static_assert(sizeof(CoggingScan) <= 12 * 1024, "preserve USB reply headroom during calibration");
constexpr float dt = .0002f, pitch = tau / cogging_points;
constexpr float nan = std::numeric_limits<float>::quiet_NaN();

void runtime() {
    CoggingConfig c;
    CoggingTable table;
    table.values[0] = 400;
    table.values[1] = -200;
    table.values.back() = -400;
    assert(std::abs(table.lookup(0) - .040f) < 1e-6f);
    assert(std::abs(table.lookup(.5f * pitch) - .010f) < 1e-6f);
    assert(std::abs(table.lookup(-.5f * pitch)) < 1e-5f);
    assert(std::abs(table.lookup(tau) - .040f) < 1e-6f);
    assert(table.lookup(nan) == 0);
    assert(!validate_cogging(c) && !c.enabled && !c.static_enabled);
    CoggingConfig edited;
    edited.static_enabled = true;
    assert(c.for_mode(Mode::free) == edited.for_mode(Mode::free));
    edited.enabled = true;
    assert(c.for_mode(Mode::free) != edited.for_mode(Mode::free));
    const auto free = edited.for_mode(Mode::free);
    edited.mode_mask = 1u << static_cast<unsigned>(Mode::free);
    assert(free == edited.for_mode(Mode::free) && !edited.for_mode(Mode::spring).enabled);
    edited.current_limit = 0;
    assert(!edited.for_mode(Mode::free).enabled);
    c.gain = nan; assert(validate_cogging(c));
    c.gain = 1.01f; assert(validate_cogging(c));
    c.gain = 1;
    c.current_limit = .101f; assert(validate_cogging(c));
    c.current_limit = .030f;
    c.mode_mask |= 1u << mode_count; assert(validate_cogging(c));
    c.mode_mask = cogging_all_modes;
    CoggingCompensator comp;
    for (int i = 0; i < mode_count; ++i) {
        const auto mode = static_cast<Mode>(i);
        auto step = [&](float speed, float room = .8f, bool allow = true) {
            return comp.step(c, table, mode, 0, speed, dt, room, allow);
        };
        c.enabled = false;
        assert(step(1) == 0);
        c.enabled = true;
        for (int j = 0; j < 200; ++j) assert(step(0) == 0);
        for (int j = 0; j < 200; ++j) step(-1);
        assert(comp.active() && step(-1) == .030f && step(1) == .030f);
        assert(step(1, .006f) == .006f && step(1, 0) == 0);
        assert(std::abs(step(17.5f) - .015f) < 1e-6f);
        assert(step(25) == 0 && !comp.active());
        for (int j = 0; j < 200; ++j) step(1);
        assert(step(0) == .030f); // brief reversal
        for (int j = 0; j < 300; ++j) step(0);
        assert(step(0) == 0 && !comp.active());
        c.static_enabled = true;
        for (int j = 0; j < 200; ++j) step(0);
        if (mode == Mode::frictionless) {
            assert(step(0) == 0 && !comp.active());
            assert(!c.for_mode(mode).static_enabled && c.for_mode(mode).gain == .8f);
            c.gain = .5f;
            c.current_limit = .05f;
            for (int j = 0; j < 200; ++j) step(-1);
            assert(step(-1) == .030f && comp.weight() == 1);
            assert(std::abs(comp.step(c, table, mode, pitch, 1, dt, .8f) + .016f) < 1e-6f);
            c.current_limit = .007f;
            assert(step(1) == .007f);
            c.gain = 0;
            assert(step(1) == 0 && !comp.active() && comp.weight() == 0);
            c.gain = 1;
            c.current_limit = .030f;
        } else assert(step(0) == .030f);
        c.mode_mask &= ~(1u << i);
        assert(step(0) == 0 && !comp.active());
        c.mode_mask = cogging_all_modes;
        c.static_enabled = false;
        assert(step(1, .1f, false) == 0);
    }
}

// Independent plant, equivalent amps. Add friction (including a direction-
// dependent spatial term), winding delay, quantization and ADC noise.
float disturbance(float a) {
    return .021f * std::sin(14*a) + .016f * std::cos(12*a) +
           .008f * std::sin(36*a + .3f) - .005f * std::cos(42*a);
}

// Unloaded return after a 0.07 rad displacement. Include the delay between
// the commanded current and the encoder's response so a self-sustaining
// oscillation cannot pass merely by crossing zero at the end of the test.
void spring_return(bool enabled, bool stationary, int sign, int delay) {
    Config c;
    c.mode = Mode::spring;
    c.strength = 20;
    CoggingConfig cfg;
    cfg.enabled = enabled;
    cfg.static_enabled = stationary;
    CoggingTable table;
    for (unsigned i = 0; i < cogging_points; ++i)
        table.values[i] = std::lround(disturbance(i * pitch) / cogging_unit);
    Haptics spring;
    AngleTracker encoder;
    CoggingCompensator comp;
    const float origin = sign > 0 ? tau - .012f : .012f;
    spring.reset(origin);
    double theta = origin + sign * .07;
    float speed = sign, iq = 0, speed2 = 0;
    std::array<float, 8> queue{};
    bool applied = false;
    for (int n = 0; n < 3000; ++n) {
        if (!(n % 2)) {
            const float quantum = tau / 16384;
            assert(encoder.update(wrap(std::round(theta / quantum) * quantum), 2 * dt));
        }
        const float v = encoder.haptic_velocity();
        const float x = origin + wrap_signed(encoder.haptic_angle((n % 2) * dt + .00013f) - origin);
        auto r = winding_detent_response(c.strength, .5f, encoder.detent_speed(), v,
                                        encoder.damping_velocity(), encoder.reversal_speed(), c.width);
        r.positive_speed = encoder.positive_speed();
        r.negative_speed = encoder.negative_speed();
        const float torque = spring.step(c, x, v, r, dt);
        const float feed = comp.step(cfg, table, c.mode, x, encoder.velocity(), dt,
                                     r.current_limit - std::abs(torque));
        applied |= feed != 0;
        queue[n % 8] = torque + feed;
        iq += .8f * (queue[(n+8-delay) % 8] - iq);
        speed += 28000.f * dt * (iq - .0005f*speed - .011f * std::tanh(speed/.35f) - disturbance(theta));
        theta += dt * speed;
        if (n >= 2000) {
            speed2 += speed*speed;
            assert(std::abs(theta - origin) < .015f);
        }
    }
    assert(applied == enabled && spring.position() == 0 && speed2 / 1000 < .25f);
}
void simulation(int direction, int64_t gap_period_us = 0) {
    const bool interrupted = gap_period_us != 0;
    CoggingScan scan;
    int64_t now = 10000;
    scan.start(now, .8f);
    assert(scan.limit() == .1f);
    uint32_t seed = 1234;
    double theta = .831;
    int64_t next_gap = 1710000;
    for (unsigned p = 0; p < CoggingScan::passes;) {
        AngleTracker encoder;
        float omega = 0, iq = 0, queued = 0;
        now += 550000;
        scan.begin_turn(now, static_cast<float>(theta));
        assert(scan.report(now).pass == p+1);
        for (unsigned j = 0; ; ++j) {
            assert(j < 80000);
            if (!(j % 2)) {
                const float count = tau / 16384;
                const float quantized = std::round(theta / count) * count;
                assert(encoder.update(wrap(quantized), 2 * dt));
            }
            const float sample = wrap(encoder.wrapped_angle() + (j % 2) * dt * encoder.haptic_velocity());
            const auto cmd = scan.drive(now, sample, encoder.velocity(), encoder.haptic_velocity(), dt);
            assert(!cmd.error && std::abs(cmd.current) <= .100001f);
            if (cmd.stop) break;
            seed = 1664525 * seed + 1013904223;
            const float noise = ((seed >> 16) / 65536.f - .5f) * .060f;
            // Reproduce recurring 40 ms periods of zero available torque
            // even with no load. The scan must overlap the missing angle,
            // including through index zero in either direction.
            if (interrupted)
                while (now >= next_gap + 40000) next_gap += gap_period_us;
            const bool fold = interrupted && now >= next_gap;
            const float request = fold ? 0 : cmd.current;
            scan.observe(sample, request, direction * (iq + noise), j % 503 != 31, fold);
            iq += .75f * (queued - iq);
            queued = direction * request;
            const float load = disturbance(theta) + (.018f + .003f * std::cos(9 * theta)) *
                std::tanh(omega / .12f) + .0005f * omega;
            omega += dt * 21000 * (direction * iq - load);
            theta += dt * omega;
            now += 200;
        }
        while (!scan.reduce(now += 200)) {}
        auto report = scan.report(now);
        if (report.busy && (!std::strcmp(report.stage, "resume") || !std::strcmp(report.stage, "retry"))) {
            assert(interrupted);
            theta += .12 * std::sin(theta * 14); // passive movement while stopped
            continue;
        }
        if (!report.busy) {
            const auto& q = report.quality;
            std::printf("pass %u %s, correlation %.4f/%.4f tracking %.4f, RMS %.4f/%.4f -> %.4f/%.4f\n",
                p+1, report.error, q.repeatability, q.speed_correlation, q.tracking_rms,
                q.speed_rms_off[0], q.speed_rms_off[1], q.speed_rms_on[0], q.speed_rms_on[1]);
            std::printf("%u resumes, %u retries, %.2f s\n", report.resumes, report.retries, report.elapsed_s);
            std::fflush(stdout);
            assert(report.passed && p + 1 == CoggingScan::passes);
        }
        ++p;
    }
    const auto report = scan.report(now);
    assert(report.passed && !report.busy && report.progress == 1);
    assert(interrupted ? report.resumes > 20 && report.elapsed_s < 300 :
                         report.resumes == 0 && report.elapsed_s < 180);
    const auto& map = scan.candidate();
    assert(valid_cogging_map(map, report.quality));
    float squared = 0;
    for (unsigned i = 0; i < cogging_points; ++i) {
        const float delta = map.lookup(i*pitch) - disturbance(i*pitch);
        squared += delta * delta;
    }
    assert(std::sqrt(squared / cogging_points) < .003f);
    auto corrupt = map;
    corrupt.values[42] = 5000;
    assert(!valid_cogging_map(corrupt, report.quality));
    auto invalid = report.quality;
    invalid.speed_rms_on[1] = invalid.speed_rms_off[1];
    assert(!valid_cogging_map(map, invalid));
    SavedCogging record{};
    const Calibration cal{true, direction, 7, 1.80274f};
    record.valid = record.enabled = 1;
    record.encoder_id = 2;
    record.direction = direction;
    record.pole_pairs = 7;
    record.electrical_zero = cal.electrical_zero;
    record.sense_gain = .15f;
    record.table = map;
    record.quality = report.quality;
    assert(record.matches(cal, 2, .15f, true));
    assert(!record.matches(cal, 2, .15f, false));
    assert(!record.matches(cal, 1, .15f, true));
    assert(!record.matches(cal, 2, .3f, true));
    assert(!record.matches({true, -direction, 7, cal.electrical_zero}, 2, .15f, true));
    assert(!record.matches({true, direction, 7, 1.80273f}, 2, .15f, true));
    record.valid = 0;
    assert(!record.matches(cal, 2, .15f, true));
    record.enabled = 0;
    assert(record.matches(cal, 2, .15f, false));
    record.static_enabled = 2;
    assert(!record.matches(cal, 2, .15f, false));
}

void failures() {
    CoggingScan scan;
    scan.start(5, .08f);
    scan.begin_turn(100, 0);
    assert(scan.drive(500, .1f, 0, 0, dt).error);
    assert(scan.drive(500, 0, 4.1f, 0, dt).error);
    assert(scan.drive(500, nan, 0, 0, dt).error);
    assert(scan.drive(500, 0, 0, 0, 0).error);
    assert(scan.drive(CoggingScan::timeout_us + 5, 0, 0, 0, dt).error);
    scan.abort(600, nullptr);
    assert(!scan.busy() && scan.report(600).cancelled);
    scan.start(700, .05f);
    scan.begin_turn(800, 0);
    assert(scan.reduce(900));
    assert(!scan.busy() && !std::strcmp(scan.report(900).error, "cogging_coverage"));
    scan.start(1000, .05f);
    scan.begin_turn(1100, 0);
    const auto capture = scan.drive(601100, .2375f, .5f, .5f, dt);
    assert(!capture.error && std::abs(capture.current) < .05f);
    scan.observe(.2375f, 0, 0, false);
    assert(scan.reduce(602100));
    assert(!std::strcmp(scan.report(602100).error, "cogging_clipped"));
}

void foldback() {
    CoggingScan scan;
    int64_t now = 1;
    scan.start(now, .1f);
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        scan.begin_turn(now, 0);
        const auto r = scan.report(now);
        assert(r.pass == 1 && r.retries == attempt && r.target_speed == .5f);
        assert(!scan.drive(now + 600000, .215f, .5f, .5f, dt).stop);
        for (int i = 0; i < 60; ++i) {
            assert(!scan.drive(now + 600000 + i*200, .215f + .0001f*i, .5f, .5f, dt).stop);
            scan.observe(.215f, .020f, .021f, true, i%3 != 2);
        }
        for (int i = 0; i < 50; ++i) {
            assert(!scan.drive(now + 612000 + i*200, .221f + .0001f*i, .5f, .5f, dt).stop);
            scan.observe(.221f, .020f, .021f, true, true);
        }
        const auto stopped = scan.drive(now + 622000, .226f, .5f, .5f, dt);
        assert(stopped.stop && !stopped.error && stopped.current == 0);
        now += 623000;
        while (!scan.reduce(now += 200)) {}
        if (!attempt) {
            const auto report = scan.report(now);
            assert(report.busy && report.rejected == 90 && report.discarded == 20 && !report.samples);
        }
        now += 600000;
    }
    assert(!scan.busy() && !std::strcmp(scan.report(now).error, "cogging_clipped"));
    scan.start(now, .1f);
    scan.begin_turn(now, 0);
    for (int i = 0; i < 20; ++i) scan.observe(0, 0, 0, false, true);
    assert(scan.drive(now + 600000, .1f, 0, 0, dt).error);

    // An interrupted ramp with no data may be restarted once. Unexpected
    // displacement while unpowered must not lead to a long reposition.
    scan.start(now, .1f);
    scan.begin_turn(now, 0);
    scan.observe(0, 0, 0, false, true);
    const auto ramp = scan.drive(now + 11000, 0, 0, 0, dt);
    assert(ramp.stop && !ramp.error && ramp.current == 0);
    assert(scan.reduce(now + 12000) && scan.report(now + 12000).resumes == 1);
    now += 600000;
    scan.begin_turn(now, 1.2f);
    const auto shifted = scan.drive(now + 200, 1.2f, 0, 0, dt);
    assert(shifted.stop && shifted.error && !std::strcmp(shifted.error, "cogging_tracking"));
}

void resume_limit() {
    CoggingScan scan;
    int64_t now = 1;
    float origin = tau - .2f;
    scan.start(now, .1f);
    for (unsigned i = 0; i < 9; ++i) {
        scan.begin_turn(now, origin);
        const auto before = scan.report(now);
        assert(before.busy && before.pass == 1 && before.resumes == i);
        // Interrupt after 0.5 s of valid-speed travel in each segment.
        // Starting at its next ramp origin takes the minimum 0.2 s return.
        const int duration_us = i ? 1075000 : 1000000;
        const float angle = wrap(origin + .5f * (i ? .75f : .875f));
        now += duration_us;
        assert(!scan.drive(now, angle, .5f, .5f, dt).stop);
        for (int n = 0; n < 12; ++n) scan.observe(angle, 0, 0, true);
        scan.observe(angle, 0, 0, false, true);
        const float end = wrap(angle + .005f);
        const auto stopped = scan.drive(now + 10000, end, .5f, .5f, dt);
        assert(stopped.stop && !stopped.error && scan.reduce(now + 11000));
        now += 550000;
        origin = wrap(end - .225f);
    }
    auto r = scan.report(now);
    assert(!r.busy && !r.passed && r.resumes == 8 && !std::strcmp(r.error, "cogging_clipped"));
    scan.start(now, .1f);
    scan.begin_turn(now, 0);
    assert(scan.report(now).pass == 1 && scan.report(now).resumes == 0);
    assert(!scan.drive(now + 200, 0, 0, 0, dt).error);
}

// Exercise quality gates independently from the simulated motor. Inject
// observations with the target and physical sensor in the same coordinate
// system, including a constant bias and unequal forward/reverse sample counts.
enum class Injection { none, coverage_retry, current_bias, inconsistent_pass, inconsistent_speed, failed_reverse };
void identification(Injection injection, const char* expected_error) {
    CoggingScan scan;
    int64_t now = 1;
    scan.start(now, .1f);
    unsigned retries = 0;
    for (unsigned p = 0; p < CoggingScan::passes && scan.busy();) {
        // Discover a late coverage gap after most scratch bins have been
        // written. Discarding this inverted turn must leave both speed sums,
        // the three-turn correlations and the verification candidate intact.
        const bool retry = injection == Injection::coverage_retry &&
            ((p == 11 && retries == 0) || (p == 14 && retries == 1));
        const float origin = p * .333f;
        scan.begin_turn(now, origin);
        assert(scan.report(now).pass == p + 1);
        const float speed = scan.report(now).target_speed;
        const float sign = speed < 0 ? -1 : 1;
        const float error = p < 14 || (p == 15 && injection == Injection::failed_reverse) ? .2f : .1f;
        for (unsigned j = 0; j < cogging_points; ++j) {
            const float t = .5f + j * pitch / std::abs(speed);
            const float angle = wrap(origin + speed * (t - .125f));
            const auto cmd = scan.drive(now + static_cast<int64_t>(t * 1e6f), angle,
                                        speed + error * std::sin(12*angle), speed, dt);
            assert(!cmd.error && !cmd.stop);
            const bool flip = retry || (injection == Injection::inconsistent_pass && p == 1) ||
                              (injection == Injection::inconsistent_speed && p >= 6);
            const float a = std::round(angle / pitch) * pitch;
            const float request = .006f + (flip ? -1.f : 1.f) * disturbance(a) +
                                  sign * (.014f + .004f * std::sin(8*a));
            const float measured = request + (injection == Injection::current_bias ? .025f : 0.f);
            const bool gap = retry && std::lround(angle / pitch) == 389;
            if (gap) scan.observe(angle, request, measured, false, true);
            const int count = gap ? 4 : speed > 0 ? 12 : 24;
            for (int n = 0; n < count; ++n) scan.observe(angle, request, measured, true);
        }
        now += 14000000;
        while (!scan.reduce(now += 200)) {}
        if (retry) {
            const auto report = scan.report(now);
            ++retries;
            assert(report.busy && report.retries == retries && !std::strcmp(report.stage, "retry"));
        } else ++p;
    }
    auto report = scan.report(now);
    assert(!report.busy && !std::strcmp(report.error, expected_error));
    assert(report.passed == (injection == Injection::none || injection == Injection::coverage_retry));
    if (report.passed) {
        assert(report.samples == 8 * (12 + 24) * cogging_points && report.min_bin_samples == 12);
        if (injection == Injection::coverage_retry)
            assert(report.retries == 2 && report.rejected == 2 && report.discarded == 36 * (cogging_points-1) + 8);
        for (unsigned i = 0; i < cogging_points; ++i)
            assert(std::abs(scan.candidate().lookup(i*pitch) - disturbance(i*pitch)) < .001f);
    }
}
} // namespace

int main() {
    runtime();
    failures();
    foldback();
    resume_limit();
    for (int sign : {-1, 1}) for (int delay : {3, 4, 5}) {
        spring_return(false, false, sign, delay);
        spring_return(true, false, sign, delay);
        spring_return(true, true, sign, delay);
    }
    for (int direction : {-1, 1}) simulation(direction);
    simulation(-1, 4180000);
    simulation(1, 4000000);
    identification(Injection::none, "none");
    identification(Injection::coverage_retry, "none");
    identification(Injection::current_bias, "cogging_current_tracking");
    identification(Injection::inconsistent_pass, "cogging_repeatability");
    identification(Injection::inconsistent_speed, "cogging_speed_correlation");
    identification(Injection::failed_reverse, "cogging_verification");
}
