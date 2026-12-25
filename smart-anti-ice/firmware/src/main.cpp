#include <Arduino.h>
#include <Adafruit_SHT31.h>
#include <DallasTemperature.h>
#include <OneWire.h>

#include "controller.h"

using namespace anti_ice;

namespace {
constexpr int leds[] = {25, 26};
constexpr int wet_switches[] = {32, 33};
constexpr int precipitation_switch = 27;
constexpr int reset_button = 13;
constexpr unsigned conversion_ms = 750;
constexpr unsigned publish_every_ms = 1000;

OneWire gutter_surface_bus(16);
OneWire gutter_cable_bus(17);
OneWire drain_surface_bus(18);
OneWire drain_cable_bus(19);
DallasTemperature probes[] = {
    DallasTemperature(&gutter_surface_bus),
    DallasTemperature(&gutter_cable_bus),
    DallasTemperature(&drain_surface_bus),
    DallasTemperature(&drain_cable_bus)
};
Adafruit_SHT31 air;
bool air_present = false;
Controller controller;
Config config;
Reading readings[2];
Output outputs[2]{};
uint32_t conversion_started = 0;
uint32_t last_publish = 0;
bool reset_was_down = false;

void start_conversion() {
    for (auto& probe : probes) probe.requestTemperatures();
    conversion_started = millis();
}

bool valid_probe(float temperature) {
    return isfinite(temperature) && temperature >= -55 && temperature <= 125;
}

void read_zones() {
    for (unsigned zone = 0; zone < 2; ++zone) {
        const float surface = probes[zone * 2].getTempCByIndex(0);
        const float cable = probes[zone * 2 + 1].getTempCByIndex(0);
        readings[zone].valid = valid_probe(surface) && valid_probe(cable);
        if (readings[zone].valid) {
            readings[zone].surface_centi_c = lroundf(surface * 100);
            readings[zone].cable_centi_c = lroundf(cable * 100);
        }
        readings[zone].wet = digitalRead(wet_switches[zone]) == LOW;
    }
}

void number_or_null(float value) {
    if (isfinite(value)) Serial.print(value, 2);
    else Serial.print("null");
}

void publish(uint32_t now) {
    Serial.printf("{\"version\":1,\"uptime_ms\":%lu,\"air_c\":", static_cast<unsigned long>(now));
    float temperature = NAN;
    float humidity = NAN;
    if (air_present) air.readBoth(&temperature, &humidity);
    number_or_null(temperature);
    Serial.print(",\"humidity_pct\":");
    number_or_null(humidity);
    Serial.printf(",\"precipitation\":%s,\"zones\":[",
                  digitalRead(precipitation_switch) == LOW ? "true" : "false");
    for (unsigned zone = 0; zone < 2; ++zone) {
        const Reading& reading = readings[zone];
        Serial.printf("%s{\"state\":%u,\"command_on\":%s,\"wet\":%s,\"surface_c\":",
                      zone == 0 ? "" : ",", static_cast<unsigned>(outputs[zone].state),
                      outputs[zone].on ? "true" : "false", reading.wet ? "true" : "false");
        number_or_null(reading.valid ? reading.surface_centi_c / 100.0f : NAN);
        Serial.print(",\"cable_c\":");
        number_or_null(reading.valid ? reading.cable_centi_c / 100.0f : NAN);
        Serial.print('}');
    }
    Serial.println("]}");
}
}  // namespace

void setup() {
    for (int pin : leds) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    for (int pin : wet_switches) pinMode(pin, INPUT_PULLUP);
    pinMode(precipitation_switch, INPUT_PULLUP);
    pinMode(reset_button, INPUT_PULLUP);
    Serial.begin(115200);
    Wire.begin(21, 22);
    air_present = air.begin(0x44);

    for (auto& probe : probes) {
        probe.begin();
        probe.setWaitForConversion(false);
    }
    start_conversion();
}

void loop() {
    const uint32_t now = millis();
    if (now - conversion_started >= conversion_ms) {
        read_zones();
        start_conversion();
    }

    const bool reset_down = digitalRead(reset_button) == LOW;
    controller.step(now, readings, config, reset_down && !reset_was_down, outputs);
    reset_was_down = reset_down;
    for (unsigned zone = 0; zone < 2; ++zone) {
        digitalWrite(leds[zone], outputs[zone].on ? HIGH : LOW);
    }

    if (now - last_publish >= publish_every_ms) {
        last_publish = now;
        publish(now);
    }
    delay(10);
}
