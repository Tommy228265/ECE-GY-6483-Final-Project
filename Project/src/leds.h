// RGB LED patterns driven by a chain of low-power timeouts: the CPU only wakes
// at LED transitions (no busy waiting, no periodic tick).
#pragma once

#include <stdint.h>

#include "mbed.h"

enum class LedPattern : uint8_t {
    Off,
    Boot,          // white flash
    Idle,          // green blip every 5 s (advertising, not connected)
    IdleConnected, // blue blip every 5 s (phone connected)
    PreAlert,      // red blinking 2.5 Hz: possible seizure, wearer may cancel
    Alert,         // fast red blinking for 30 s, then a red blip every 2 s
    Cancelled,     // yellow flash, then back to idle
    Fault,         // magenta double blip every 3 s
    Learning,      // cyan blip every 2 s
};

class Leds {
public:
    Leds(PinName r, PinName g, PinName b);
    void play(LedPattern p);
    LedPattern current() const { return pattern_; }
    void setIdle(LedPattern idle) { idle_ = idle; }   // pattern to return to after one-shot ones

    struct Step {
        uint8_t rgb;      // bit0 red, bit1 green, bit2 blue
        uint16_t ms;
    };

private:
    void set(uint8_t rgb);
    void step();          // timeout callback (interrupt context)
    void load(LedPattern p);

    mbed::DigitalOut r_, g_, b_;
    mbed::LowPowerTimeout timeout_;
    const Step* steps_ = nullptr;
    uint8_t count_ = 0, index_ = 0;
    int16_t repeats_ = -1;        // -1 = forever
    LedPattern pattern_ = LedPattern::Off, next_ = LedPattern::Off, idle_ = LedPattern::Idle;
};
