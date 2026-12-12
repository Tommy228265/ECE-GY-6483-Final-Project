#include "leds.h"

using namespace std::chrono;

namespace {
constexpr uint8_t R = 1, G = 2, B = 4;
}  // namespace

// Pattern tables: (color, duration) steps.
static const Leds::Step* tableFor(LedPattern p, uint8_t& n, int16_t& repeats, LedPattern& next);

Leds::Leds(PinName r, PinName g, PinName b) : r_(r, 1), g_(g, 1), b_(b, 1) {}

void Leds::set(uint8_t rgb) {
    // active-low LEDs
    r_ = (rgb & R) ? 0 : 1;
    g_ = (rgb & G) ? 0 : 1;
    b_ = (rgb & B) ? 0 : 1;
}

void Leds::load(LedPattern p) {
    pattern_ = p;
    steps_ = tableFor(p, count_, repeats_, next_);
    if (next_ == LedPattern::Off && repeats_ >= 0) next_ = idle_;
    index_ = 0;
}

void Leds::play(LedPattern p) {
    timeout_.detach();
    load(p);
    if (!steps_) {
        set(0);
        return;
    }
    step();
}

void Leds::step() {
    if (index_ >= count_) {
        index_ = 0;
        if (repeats_ > 0) repeats_--;
        if (repeats_ == 0) {
            load(next_);
            if (!steps_) {
                set(0);
                return;
            }
        }
    }
    const Step& s = steps_[index_++];
    set(s.rgb);
    timeout_.attach(mbed::callback(this, &Leds::step), milliseconds(s.ms));
}

// ---------------------------------------------------------------------------
static const Leds::Step kBoot[] = {{R | G | B, 400}, {0, 200}};
static const Leds::Step kIdle[] = {{G, 30}, {0, 4970}};
static const Leds::Step kIdleConn[] = {{B, 30}, {0, 4970}};
static const Leds::Step kPreAlert[] = {{R, 200}, {0, 200}};
static const Leds::Step kAlertFast[] = {{R, 100}, {0, 100}};
static const Leds::Step kAlertSlow[] = {{R, 100}, {0, 1900}};
static const Leds::Step kCancelled[] = {{R | G, 800}, {0, 200}};
static const Leds::Step kFault[] = {{R | B, 80}, {0, 150}, {R | B, 80}, {0, 2690}};
static const Leds::Step kLearning[] = {{G | B, 50}, {0, 1950}};

// Alert: fast blinking for 30 s (150 x 200 ms), then the slow reminder.
// The slow reminder is represented by a hidden pattern value.
static const LedPattern kAlertSlowPattern = (LedPattern)200;

static const Leds::Step* tableFor(LedPattern p, uint8_t& n, int16_t& repeats, LedPattern& next) {
    next = LedPattern::Off;
    repeats = -1;
    switch (p) {
        case LedPattern::Boot: n = 2; repeats = 1; return kBoot;
        case LedPattern::Idle: n = 2; return kIdle;
        case LedPattern::IdleConnected: n = 2; return kIdleConn;
        case LedPattern::PreAlert: n = 2; return kPreAlert;
        case LedPattern::Alert: n = 2; repeats = 150; next = kAlertSlowPattern; return kAlertFast;
        case LedPattern::Cancelled: n = 2; repeats = 2; return kCancelled;
        case LedPattern::Fault: n = 4; repeats = 3; return kFault;
        case LedPattern::Learning: n = 2; return kLearning;
        default:
            if (p == kAlertSlowPattern) { n = 2; return kAlertSlow; }
            n = 0;
            return nullptr;
    }
}
