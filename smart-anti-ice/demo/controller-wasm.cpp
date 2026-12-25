#include "controller.h"

using namespace anti_ice;

namespace {
Controller controller;
Config config;
Reading readings[2];
Output outputs[2];
}

extern "C" {

void restart() {
    controller = Controller{};
    config = Config{};
}

void configure(int start, int stop, unsigned dry_ms) {
    config.start_centi_c = start;
    config.stop_centi_c = stop;
    config.dry_ms = dry_ms;
}

void sample(unsigned zone, int surface, int cable, int wet, int valid, int unexpected_current) {
    readings[zone] = {static_cast<int16_t>(surface), static_cast<int16_t>(cable),
                      valid != 0, wet != 0, unexpected_current != 0};
}

void request(unsigned zone, unsigned mode, unsigned now) {
    controller.request(zone, static_cast<Mode>(mode), now);
}

void tick(unsigned now, int reset) {
    controller.step(now, readings, config, reset != 0, outputs);
}

int state(unsigned zone) { return static_cast<int>(outputs[zone].state); }
int heating(unsigned zone) { return outputs[zone].on; }

}
