#include "reference_modes.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <cstring>

namespace {
constexpr float degree = knob::pi / 180.0f;
void check(bool condition, const char* message) {
    if (!condition) { std::fprintf(stderr, "%s\n", message); std::exit(1); }
}
void near(float value, float expected, const char* message, float tolerance = 1e-5f) {
    check(std::abs(value - expected) <= tolerance, message);
}
void fast_winding_response() {
    knob::ReferenceHaptics h;
    const auto fast = knob::winding_detent_response(20, .8f, 30, 30, 30);
    auto c = knob::default_reference_config(8);
    c.position = 4;
    h.reset(0, 8, c);
    near(h.step(8, c, 4 * degree, 30, .0002f, .8f, fast), -.22f, "interior fast braking cap");
    near(h.step(8, c, 4 * degree, 30, .0002f, .8f), -.8f, "original response retained");
    h.step(8, c, 6 * degree, 30, .0002f, .8f, fast);
    check(h.position() == 3, "reference count tracks a fast crossing");
    c.position = c.min_position;
    h.reset(0, 8, c);
    near(h.step(8, c, 4 * degree, 30, .0002f, .8f, fast), -.22f, "fast endpoint impact is limited too");
    c = knob::default_reference_config(10);
    c.position = 5;
    h.reset(0, 10, c);
    near(h.step(10, c, degree, 30, .0002f, .8f, fast), -30 * c.damping, "magnetic gap stays a gap");
    c = knob::default_reference_config(1);
    h.reset(0, 1, c);
    near(h.step(1, c, degree, 30, .0002f, .8f, fast), 0, "smooth preset remains free");
}
void overtravel_and_recovery() {
    constexpr float dt = .0002f;
    for (float sign : {-1.f, 1.f}) {
        auto c = knob::default_reference_config(8);
        const bool positive = sign > 0;
        c.position = positive ? c.max_position : c.min_position;
        knob::ReferenceHaptics h;
        h.reset(0, 8, c);
        const float far = sign * (31 * c.width + 2);
        const auto impact = knob::winding_detent_response(c.strength, .5f, 30, 30 * sign, 30 * sign);
        for (int i = 0; i < 3; ++i) {
            const float iq = h.step(8, c, far, 30 * sign, dt, .8f, impact);
            check(sign * iq < 0 && std::abs(iq) <= .22001f, "impact envelope through overtravel");
        }
        check(h.position() == (positive ? c.min_position : c.max_position), "saturate at final detent");
        auto returning = knob::winding_detent_response(c.strength, .5f, 8, -6 * sign, -6 * sign);
        if (positive) returning.negative_speed = 8;
        else returning.positive_speed = 8;
        auto command = [&](float speed) { return sign * h.step(8, c, far, -speed * sign, dt, .8f, returning); };
        check(command(4) < 0 && command(7) > 0, "brake on return even many detents beyond endpoint");
        check(std::abs(command(2) - command(1)) <= .02001f, "no high incremental gain on reversal");
        check(std::abs(command(0)) <= .106f, "do not rearm spring at a momentary stop");
        const auto still = knob::winding_detent_response(c.strength, .5f, 0, 0, 0);
        near(sign * h.step(8, c, far, 0, dt, .8f, still), -.5f, "restore static endpoint authority");
        near(sign * h.step(8, c, far, 0, dt, .05f, still), -.05f, "respect lower configured current");
    }
}
void resume_after_full_turns() {
    for (int preset : {4, 7, 8}) for (int sign : {-1, 1}) {
        auto c = knob::default_reference_config(preset);
        c.position = sign > 0 ? c.min_position : c.max_position;
        check(c.bounded, "bounded preset required");
        knob::ReferenceHaptics h;
        h.reset(.2f, preset, c);
        const float far = .2f + sign * (11 * knob::tau + .045f);
        h.step(preset, c, far, 50, .0002f, .8f);
        near(h.release_endstop(c, .2f + sign * 6.f), 0, "retain less than one turn");
        near(h.release_endstop(c, .2f - sign * 7.f), 0, "inward motion does not move limit");
        near(h.release_endstop(c, far), 11, "discard fully muted external rotations");
        near(h.sub_position() * c.width, -sign * .045f, "retain physical endpoint angle", .00002f);
        near(h.release_endstop(c, far), 0, "no second release");
        const float force = h.step(preset, c, far, 0, .0002f, .8f);
        check(sign * force <= 0 && h.position() == c.position, "return without a synthetic crossing");
        h.step(preset, c, far - sign * (.045f + c.width), 0, .0002f, .8f);
        check(h.position() == c.position + sign, "one real inward detent after release");
        c.bounded = false;
        h.reset(0, preset, c);
        near(h.release_endstop(c, far), 0, "never move free lattice");
    }
}
void confirmed_crossing_and_capture() {
    constexpr float dt = .0002f;
    for (int preset : {4, 8}) {
        for (int sign : {-1, 1}) {
            auto config = knob::default_reference_config(preset);
            config.position = sign > 0 ? 1 : 0;
            const float w = config.width;
            knob::ReferenceHaptics h;
            h.reset(0, preset, config);
            auto limits = knob::winding_detent_response(config.strength, .5f, 1, sign, sign);
            limits.angle_lead = sign * .02f * w;
            // Predicting a crossing is allowed for torque only. Even a
            // sequence of repeated ADC ticks must not advance the count.
            for (int tick = 0; tick < 25; ++tick) {
                const float requested = h.step(preset, config, sign * .56f * w, sign, dt, .8f, limits);
                check(sign * requested <= 0 && std::abs(requested) <= .50001f, "resist before snap");
                check(h.position() == config.position, "lead must not count a crossing");
                near(h.sub_position(), -sign * .54f, "fraction uses measured position");
            }
            limits.angle_lead = 0;
            const auto first = h.step(preset, config, sign * .56f * w, sign, dt, .8f, limits);
            check(h.position() == config.position - sign, "measured crossing switches once");
            near(first, -sign * limits.damping_floor, "damping without an initial attraction step");
            float previous = first * sign;
            for (int i = 0; i < 15; ++i) {
                const auto next = sign * h.step(preset, config, sign * .56f * w, sign, dt, .8f, limits);
                check(next >= previous - 1e-6f && next <= previous + .09f, "bounded smooth capture");
                previous = next;
            }
            check(previous > .3f, "retain holding force");
            h.step(preset, config, sign * .48f * w, -sign, dt, .8f, limits);
            check(h.position() == config.position - sign, "snap hysteresis prevents a second click");
            h.step(preset, config, sign * .44f * w, -sign, dt, .8f, limits);
            check(h.position() == config.position, "real return crossing accepted");
            // A terminal detent passes through a single continuous
            // damping law either side of its center.
            h.reset(0, preset, config);
            const auto inside = h.step(preset, config, sign * 1e-7f, sign, dt, .8f, limits);
            const auto outside = h.step(preset, config, -sign * 1e-7f, sign, dt, .8f, limits);
            near(inside, outside, "no damping step at endpoint");
        }
    }
}
void parameter_validation() {
    using knob::default_reference_config;
    using knob::validate_reference_config;
    for (int preset = 0; preset < knob::reference_config_count; ++preset)
        check(!validate_reference_config(default_reference_config(preset), preset), "every shipped default must validate");
    check(validate_reference_config(default_reference_config(0), -1), "negative preset rejected");
    check(validate_reference_config(default_reference_config(0), 12), "frictionless cannot enter reference bank");
    check(!default_reference_config(0).bounded && !default_reference_config(1).bounded,
          "free defaults explicitly advertise unbounded geometry");
    check(default_reference_config(0).max_position == -1, "old unbounded range default preserved");

    constexpr float knob::ReferenceModeConfig::* numbers[] = {
        &knob::ReferenceModeConfig::width, &knob::ReferenceModeConfig::endstop,
        &knob::ReferenceModeConfig::snap, &knob::ReferenceModeConfig::bias,
        &knob::ReferenceModeConfig::strength, &knob::ReferenceModeConfig::damping,
        &knob::ReferenceModeConfig::scale, &knob::ReferenceModeConfig::friction,
        &knob::ReferenceModeConfig::click, &knob::ReferenceModeConfig::endstop_damping,
    };
    for (const auto member : numbers) {
        auto config = default_reference_config(0);
        config.*member = std::numeric_limits<float>::quiet_NaN();
        check(validate_reference_config(config, 0), "NaN reference parameter rejected");
        config.*member = std::numeric_limits<float>::infinity();
        check(validate_reference_config(config, 0), "infinite reference parameter rejected");
        config.*member = -1;
        check(validate_reference_config(config, 0), "negative reference parameter rejected");
    }
    auto config = default_reference_config(0);
    config.width = degree; check(!validate_reference_config(config, 0), "minimum width accepted");
    config.width = knob::pi; check(!validate_reference_config(config, 0), "maximum width accepted");
    config.width = .99f * degree; check(validate_reference_config(config, 0), "subdegree width rejected");
    config = default_reference_config(0);
    config.strength = 1000; config.damping = .5f; config.scale = 1;
    config.friction = .45f; config.click = .45f; config.endstop = 20;
    config.snap = 2; config.bias = 1.5f;
    check(!validate_reference_config(config, 0), "advertised upper boundaries accepted together");
    constexpr float maxima[] = {knob::pi, 20, 2, 1.5f, 1000, .5f, 1, .45f, .45f, .5f};
    for (unsigned i = 0; i < std::size(numbers); ++i) {
        auto over = default_reference_config(0);
        over.*numbers[i] = std::nextafter(maxima[i], std::numeric_limits<float>::infinity());
        check(validate_reference_config(over, 0), "one float32 step above a numeric maximum rejected");
    }
    config = default_reference_config(11);
    config.bias = config.snap;
    check(validate_reference_config(config, 11), "zero inward snap threshold rejected");
    config.bias = .51f;
    check(validate_reference_config(config, 11), "less than 0.05 snap margin rejected");
    config = default_reference_config(0); config.bounded = true;
    check(validate_reference_config(config, 0), "enabling bounds requires valid explicit range");
    config.min_position = -2; config.max_position = 2; config.position = 3;
    check(validate_reference_config(config, 0), "initial position outside bounds rejected");
    config.position = 2;
    check(!validate_reference_config(config, 0), "initial position on endstop accepted");
    config.position = 10001; config.bounded = false;
    check(validate_reference_config(config, 0), "unbounded initial position still has serialization bounds");
    config = default_reference_config(10);
    config.magnetic_positions[1] = config.magnetic_positions[0];
    check(validate_reference_config(config, 10), "duplicate magnetic position rejected");
    config = default_reference_config(10); config.max_position = 20;
    check(validate_reference_config(config, 10), "magnetic positions outside new travel rejected");
    config = default_reference_config(10); config.magnetic_count = 9;
    check(validate_reference_config(config, 10), "oversized magnetic count rejected before indexing");
    config = default_reference_config(10);
    check(validate_reference_config(config, 8), "magnetic list cannot silently affect another preset");
    config.magnetic_count = 0;
    check(!validate_reference_config(config, 10), "empty magnetic list gives continuous smooth interior");
}

void parity_and_independence() {
    // Differential sweep against the established controller, including snaps,
    // reversals, saturation, idle centers and positive-work attenuation.
    for (float width : {1*degree, 10*degree, 60*degree})
    for (float gain : {1.0f, 20.0f, 100.0f})
    for (float damping : {0.0f, .003f, .04f}) {
        knob::Config old; old.mode=knob::Mode::detents; old.width=width;
        old.strength=gain; old.damping=damping; old.current_limit=.8f;
        auto c=knob::default_reference_config(0);
        c.width=width; c.strength=gain; c.damping=damping; c.snap=old.snap;
        c.scale=1; c.friction=0; c.click_enabled=false;
        knob::Haptics a; knob::ReferenceHaptics b; a.reset(0); b.reset(0,0,c);
        for (int n=0;n<1200;++n) {
            const float angle=4*width*std::sin(n*.013f);
            const float velocity=35*std::cos(n*.013f);
            near(b.step(0,c,angle,velocity,.001f,.8f),a.step(old,angle,velocity),
                 "new detent must match original current curve at equal settings",2e-4f);
            check(b.position()==-a.position(), "reference logical direction preserved");
        }
    }
    // Bounded geometry has opposite logical numbering but identical physical
    // force, including direct endpoint springs and explicit endpoint damping.
    {
        knob::Config old; old.mode=knob::Mode::bounded; old.min_position=-3; old.max_position=3;
        auto c=knob::default_reference_config(8); c.min_position=-3;c.max_position=3;c.position=0;
        c.strength=old.strength;c.damping=old.damping;c.endstop=old.endstop;c.width=old.width;
        c.endstop_damping=knob::elastic_min_damping;
        knob::Haptics a; knob::ReferenceHaptics b; a.reset(0); b.reset(0,8,c);
        for(int n=0;n<2000;++n){
            const float angle=1.2f*std::sin(n*.013f), velocity=30*std::cos(n*.013f);
            near(b.step(8,c,angle,velocity,.001f,.8f),a.step(old,angle,velocity),
                 "bounded detents and endpoints match original physical current",2e-4f);
        }
    }
    auto defaults=knob::default_reference_modes(), edited=defaults;
    edited[8].strength=37; edited[8].damping=.002f; edited[8].width=20*degree;
    for(int i=0;i<12;++i) if(i!=8)
        check(knob::same_reference_config(defaults[i],edited[i]),"per-mode tuning must not leak");
    knob::ReferenceHaptics h;
    auto c=defaults[8]; c.bounded=false; c.strength=1000;
    h.reset(0,8,c);
    near(h.step(8,c,3*degree,0,.001f,.8f),-.8f,"new detents use operating limit instead of old 450mA ceiling");
    near(h.step(8,c,3*degree,0,.001f,.2f),-.2f,"lower operating limit is enforced");
    c=defaults[2]; c.endstop=2; c.endstop_damping=.01f;
    h.reset(0,2,c);
    near(h.step(2,c,2*degree,1,.001f,.8f),-2*2*degree-.01f,
         "endpoint has direct gain, no dead zone, independent endpoint damping");
    c.endstop_damping=0; h.reset(0,2,c);
    near(h.step(2,c,2*degree,1,.001f,.8f),-2*2*degree,"zero endpoint damping is honored");
    c=defaults[7]; h.reset(0,7,c);
    check(h.step(7,c,.4f*degree,0,.001f,.8f)<-.1f,"fine detents have real center restoring torque without a pulse");
    for(int i=0;i<12;++i)check(!defaults[i].click_enabled,"factory clicks opt in only");
}
void optional_clicks() {
    auto c=knob::default_reference_config(0); c.strength=0;c.damping=0;c.click=.2f;
    knob::ReferenceHaptics h;
    h.reset(0,0,c);
    near(h.step(0,c,6*degree,0,.001f,.8f),0,"disabled click amplitude cannot generate pulses");
    c.click_enabled=true;h.reset(0,0,c);
    near(h.step(0,c,6*degree,0,.001f,.8f),-.2f,"first lobe opposes positive crossing");
    near(h.step(0,c,6*degree,0,.002f,.8f),.2f,"second lobe reverses");
    near(h.step(0,c,6*degree,0,.002f,.8f),0,"pulse stops after four milliseconds");
    h.reset(0,0,c);
    near(h.step(0,c,-6*degree,0,.001f,.8f),.2f,"reverse crossing reverses pulse consistently");
    h.reset(0,0,c);
    near(h.step(0,c,6*degree,0,.001f,.8f),-.2f,"rapid train first lobe");
    near(h.step(0,c,16*degree,0,.001f,.8f),-.2f,"crossing cannot reset pulse clock");
    near(h.step(0,c,26*degree,0,.001f,.8f),.2f,"release lobe survives rapid crossings");
    near(h.step(0,c,36*degree,0,.001f,.8f),.2f,"release lobe completes before retrigger");
    near(h.step(0,c,36*degree,0,.001f,.8f),0,"train ends without residual click current");
    c.click_enabled=false;h.reset(0,0,c);
    near(h.step(0,c,6*degree,0,.001f,.8f),0,"reset clears any outstanding pulse");
}
void geometry_and_migration() {
    knob::ReferenceHaptics h;
    auto c=knob::default_reference_config(10);
    h.reset(0,10,c);near(h.step(10,c,-2*degree,0,.001f,.8f),0,"magnetic gaps have no spring");
    h.step(10,c,-14*degree,0,.001f,.8f);
    check(h.position()==2,"magnetic position retained");
    check(h.step(10,c,-16*degree,0,.001f,.8f)>0,"selected magnet has restoring force");
    c=knob::default_reference_config(11);h.reset(0,11,c);
    h.step(11,c,-56*degree,0,.001f,.8f);check(h.position()==0,"center bias delays outward snap");
    h.step(11,c,-58*degree,0,.001f,.8f);check(h.position()==1,"outward threshold advances");
    h.step(11,c,-50*degree,0,.001f,.8f);check(h.position()==0,"return threshold retains bias");
    auto old=knob::legacy_reference_modes();auto migrated=knob::default_reference_modes();
    check(knob::migrate_reference_modes(old,migrated),"v1 defaults migrate");
    for(int i=0;i<12;++i)check(knob::same_reference_config(migrated[i],knob::default_reference_config(i)),"untouched defaults receive optimized presets");
    old[8].width=20*degree;old[8].strength=30;old[8].damping=.2f;old[8].click=.3f;
    check(knob::migrate_reference_modes(old,migrated),"customized v1 bank migrates");
    near(migrated[8].strength,6,"legacy P converted to physical units");
    near(migrated[8].damping,.04f,"legacy D converted to physical units");
    near(migrated[8].endstop,.8f,"legacy endpoint factor converted");
    near(migrated[8].width,20*degree,"custom geometry retained");
    near(migrated[8].scale,1,"converted gains not multiplied twice");
    check(!migrated[8].click_enabled&&migrated[8].click==.3f,"legacy amplitude retained but pulses opt-in");
    auto before=migrated;old[11].width=0;
    check(!knob::migrate_reference_modes(old,migrated),"invalid v1 bank rejects atomically");
    for(int i=0;i<12;++i)check(knob::same_reference_config(before[i],migrated[i]),"failed migration preserves destination");
    for(int i=0;i<12;++i){
        h.reset(0,i);near(h.step(i,0,0,.001f,.8f),0,"defaults quiet at start");
        near(h.step(i,1,1,.03f,.8f),0,"stale dt prevents output");
        near(h.step(i,1,1,.001f,0),0,"zero budget prevents output");
    }
}
}
int main(){parameter_validation();parity_and_independence();optional_clicks();geometry_and_migration();fast_winding_response();overtravel_and_recovery();resume_after_full_turns();confirmed_crossing_and_capture();
    std::puts("Shared-detent parity, independent gains, optional pulses, geometry and v1 migration passed.");}
