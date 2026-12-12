// Sample-by-sample fall detector.
//
// A fall is reported for the sequence
//   1. free fall: |a| below freeFallG for at least freeFallMin samples, then an
//      impact |a| >= impactAfterFreeFallG within impactWindow samples, OR a hard
//      impact |a| >= impactAloneG without a clear free-fall phase (wrist hitting
//      the floor first), followed by
//   2. a settling time (bounces are ignored), and
//   3. stillness: |a| stays within a small range for stillSamples samples.
// Running on every sample (not on the 1 s feature windows) lets the detector see
// the short free-fall phase and report about 3 s after the impact.
//
// During a seizure the wearer keeps shaking after a fall, so stillness never
// comes: seizureFallConfig() requires a longer free fall instead (convulsions
// pass through low |a| quickly) and reports right after the impact.
#pragma once

#include <stdint.h>

namespace synapsense {

struct FallConfig {
    float freeFallG = 0.6f;            // |a| below this = free fall
    uint16_t freeFallMin = 3;          // samples (about 60 ms at 52 Hz)
    float impactAfterFreeFallG = 1.8f; // impact threshold after a free fall
    float impactAloneG = 2.8f;         // impact threshold without a free fall
    uint16_t impactWindow = 26;        // samples after the free fall to find the impact (0.5 s)
    uint16_t settleSamples = 26;       // ignored after the impact (0.5 s)
    uint16_t stillSamples = 104;       // stillness required (2 s); 0 = report after the settling time
    float stillRangeG = 0.15f;         // max - min of |a| allowed while still
    uint16_t maxWaitSamples = 416;     // give up if not still within 8 s
};

// Fall while convulsing: free fall >= 12 samples (0.23 s, about a 26 cm drop) below
// 0.5 g, then an impact >= 2 g within 0.5 s. No impact-only path and no stillness.
inline FallConfig seizureFallConfig() {
    FallConfig c;
    c.freeFallG = 0.5f;
    c.freeFallMin = 12;
    c.impactAfterFreeFallG = 2.0f;
    c.impactAloneG = 1e9f;
    c.stillSamples = 0;
    return c;
}

class FallDetector {
public:
    explicit FallDetector(const FallConfig& cfg = FallConfig()) : cfg_(cfg) {}

    // Feed one sample (g). Returns true once when a fall is confirmed.
    bool update(float ax, float ay, float az);
    void reset();

    float peakG() const { return peak_; }               // impact peak of the last fall
    bool freeFallSeen() const { return freeFall_; }     // last fall had a free-fall phase
    uint32_t impactSample() const { return impactN_; }  // sample index of the impact

private:
    enum class St : uint8_t { Idle, FreeFall, AwaitImpact, Settle, Still };
    void startImpact(float m);

    FallConfig cfg_;
    St st_ = St::Idle;
    uint32_t n_ = 0;
    uint16_t count_ = 0;
    uint16_t timer_ = 0;
    uint16_t waited_ = 0;
    float lo_ = 0.f, hi_ = 0.f;
    float peak_ = 0.f;
    bool freeFall_ = false;
    uint32_t impactN_ = 0;
};

}  // namespace synapsense
