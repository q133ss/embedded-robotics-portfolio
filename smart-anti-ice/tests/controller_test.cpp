#include <cassert>
#include <iostream>

#include "controller.h"

using namespace anti_ice;

int main() {
    Controller control;
    Config config;
    Reading readings[2]{};
    Output outputs[2]{};
    const auto step = [&](uint32_t now, bool reset = false) {
        control.step(now, readings, config, reset, outputs);
    };

    step(0);
    assert(outputs[0].state == State::sensor_fault && !outputs[0].on);
    readings[0] = {-100, 100, true, true, false};
    readings[1] = {-100, 100, true, false, false};
    step(50);
    assert(outputs[0].state == State::heating && outputs[0].on);
    assert(outputs[1].state == State::drain_support && outputs[1].on);
    readings[0].surface_centi_c = 350;
    step(100);
    assert(outputs[0].on);
    readings[0].wet = false;
    step(150);
    assert(outputs[0].state == State::drying && outputs[0].on && outputs[1].on);
    step(15149);
    assert(outputs[0].on);
    step(15150);
    assert(outputs[0].state == State::watching && !outputs[0].on && !outputs[1].on);
    readings[0].wet = true;
    readings[0].surface_centi_c = 400;
    step(15200);
    assert(outputs[0].state == State::warm && !outputs[0].on);
    readings[0].surface_centi_c = 350;
    step(15250);
    assert(!outputs[0].on);
    readings[0].surface_centi_c = 300;
    step(15300);
    assert(outputs[0].on);

    readings[1].valid = false;
    step(15400);
    assert(outputs[0].state == State::blocked && !outputs[0].on);
    assert(outputs[1].state == State::sensor_fault && !outputs[1].on);
    readings[1].valid = true;
    control.request(1, Mode::off, 15500);
    step(15500);
    assert(outputs[0].state == State::blocked && !outputs[0].on);
    control.request(1, Mode::automatic, 15600);
    readings[0].cable_centi_c = 4500;
    step(15600, true);
    assert(outputs[0].state == State::overheat && !outputs[0].on);
    readings[0].cable_centi_c = 4001;
    step(15650, true);
    assert(outputs[0].state == State::overheat);
    readings[0].cable_centi_c = 4000;
    step(15700);
    assert(outputs[0].state == State::overheat);
    step(15750, true);
    assert(outputs[0].on);

    readings[0].wet = false;
    control.request(0, Mode::off, 15900);
    readings[0].current_with_output_off = true;
    step(15900);
    assert(outputs[0].state == State::unexpected_current && !outputs[0].on);
    step(15950, true);
    assert(outputs[0].state == State::unexpected_current);
    readings[0].current_with_output_off = false;
    step(16000, true);
    assert(outputs[0].state == State::manual_off);

    constexpr uint32_t near_wrap = UINT32_MAX - 1000;
    control.request(0, Mode::timed, near_wrap);
    step(near_wrap);
    assert(outputs[0].state == State::manual_on && outputs[1].on);
    step(near_wrap + 14999);
    assert(outputs[0].on);
    step(near_wrap + 15000);
    assert(!outputs[0].on);
    control.request(0, Mode::timed, 18000);
    readings[0].valid = false;
    step(18100);
    readings[0].valid = true;
    step(18200);
    assert(!outputs[0].on);

    // The timed manual run duration comes from Config::timed_ms, not a literal.
    readings[0].surface_centi_c = 350;
    step(18300);
    assert(outputs[0].state == State::watching && !outputs[0].on);
    Config short_timed = config;
    short_timed.timed_ms = 5000;
    control.request(0, Mode::timed, 18500);
    control.step(18500, readings, short_timed, false, outputs);
    assert(outputs[0].state == State::manual_on && outputs[0].on);
    control.step(23499, readings, short_timed, false, outputs);
    assert(outputs[0].state == State::manual_on && outputs[0].on);
    control.step(23500, readings, short_timed, false, outputs);
    assert(outputs[0].state == State::watching && !outputs[0].on);

    std::cout << "Controller scenarios passed\n";
}
