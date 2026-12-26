#pragma once

#include <stdint.h>

namespace anti_ice {

enum class Mode : uint8_t { automatic, off, timed };
enum class State : uint8_t {
    warm, watching, heating, drying, manual_off, manual_on,
    sensor_fault, overheat, blocked, drain_support, unexpected_current
};

struct Config {
    int16_t start_centi_c = 300;
    int16_t stop_centi_c = 400;
    int16_t max_cable_centi_c = 4500;
    uint32_t dry_ms = 15000;
    uint32_t timed_ms = 15000;
};

struct Reading {
    int16_t surface_centi_c = 0;
    int16_t cable_centi_c = 0;
    bool valid = false;
    bool wet = false;
    bool current_with_output_off = false;
};

struct Output {
    State state;
    bool on;
};

class Zone {
public:
    bool available() const { return available_; }

    void request(Mode mode, uint32_t now) {
        mode_ = mode;
        manual_started_ = now;
        drying_ = false;
        was_wet_ = false;
    }

    void check(const Reading& reading, const Config& config, bool reset) {
        const bool hot = reading.valid && reading.cable_centi_c >= config.max_cable_centi_c;
        if (hot) hot_latched_ = true;
        if (reading.current_with_output_off) current_latched_ = true;
        if (reset && reading.valid && !reading.current_with_output_off &&
            reading.cable_centi_c <= config.max_cable_centi_c - 500) {
            hot_latched_ = false;
            current_latched_ = false;
        }
        if (!reading.valid || hot_latched_ || current_latched_) {
            if (mode_ == Mode::timed) mode_ = Mode::automatic;
        }
        available_ = reading.valid && !hot_latched_ && !current_latched_ && mode_ != Mode::off;
    }

    Output step(uint32_t now, const Reading& reading, const Config& config,
                bool path_available, bool force_drain = false) {
        if (current_latched_) return stop(State::unexpected_current);
        if (hot_latched_) return stop(State::overheat);
        if (!reading.valid) {
            cold_ = false;
            return stop(State::sensor_fault);
        }
        if (mode_ == Mode::off) return stop(State::manual_off);
        if (!path_available) {
            if (mode_ == Mode::timed) mode_ = Mode::automatic;
            return stop(State::blocked);
        }
        if (mode_ == Mode::timed) {
            if (now - manual_started_ < config.timed_ms) return {State::manual_on, true};
            mode_ = Mode::automatic;
        }

        if (reading.surface_centi_c <= config.start_centi_c) cold_ = true;
        if (reading.surface_centi_c >= config.stop_centi_c) cold_ = false;
        if (!cold_) {
            stop(State::warm);
            return force_drain ? Output{State::drain_support, true} : Output{State::warm, false};
        }
        if (reading.wet) {
            was_wet_ = true;
            drying_ = false;
            return {State::heating, true};
        }
        if (was_wet_) {
            was_wet_ = false;
            drying_ = true;
            dry_started_ = now;
        }
        if (drying_ && now - dry_started_ < config.dry_ms) return {State::drying, true};
        drying_ = false;
        return force_drain ? Output{State::drain_support, true} : Output{State::watching, false};
    }

private:
    Output stop(State state) {
        drying_ = false;
        was_wet_ = false;
        return {state, false};
    }

    Mode mode_ = Mode::automatic;
    uint32_t manual_started_ = 0;
    uint32_t dry_started_ = 0;
    bool cold_ = false;
    bool was_wet_ = false;
    bool drying_ = false;
    bool available_ = false;
    bool hot_latched_ = false;
    bool current_latched_ = false;
};

class Controller {
public:
    void request(unsigned zone, Mode mode, uint32_t now) {
        zones_[zone].request(mode, now);
    }

    void step(uint32_t now, const Reading (&readings)[2], const Config& config,
              bool reset, Output (&outputs)[2]) {
        zones_[0].check(readings[0], config, reset);
        zones_[1].check(readings[1], config, reset);
        outputs[0] = zones_[0].step(now, readings[0], config, zones_[1].available());
        outputs[1] = zones_[1].step(now, readings[1], config, true, outputs[0].on);
    }

private:
    Zone zones_[2];
};

}  // namespace anti_ice
