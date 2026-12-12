#include "synth.h"

#include <math.h>

#include "features.h"

namespace synapsense {

namespace {
constexpr float kTwoPi = 6.28318531f;
}

SyntheticSignal::SyntheticSignal(Scenario s, uint32_t seed) : sc_(s), rng_(seed * 2654435761u + 1u) {}

float SyntheticSignal::timeS() const { return n_ / kFs; }

float SyntheticSignal::noise() {
    rng_ = rng_ * 1664525u + 1013904223u;
    return ((rng_ >> 8) & 0xFFFF) / 32768.f - 1.f;
}

void SyntheticSignal::next(float a[3], float g[3]) {
    const float t = n_ / kFs;
    const float dt = 1.f / kFs;
    // Rest posture: forearm roughly horizontal, gravity mostly on z.
    a[0] = 0.10f; a[1] = 0.20f; a[2] = 0.97f;
    g[0] = g[1] = g[2] = 0.f;
    float dyn[3] = {0.f, 0.f, 0.f};
    float rot[3] = {0.f, 0.f, 0.f};

    switch (sc_) {
        case Scenario::Rest:
            break;

        case Scenario::Seizure: {
            if (t < 10.f) {
                // rest
            } else if (t < 20.f) {
                // Tonic phase: stiffening, posture change and 12 Hz tremor
                a[0] = 0.45f; a[2] = 0.85f;
                const float tr = sinf(kTwoPi * 12.f * t);
                dyn[0] = 0.08f * tr; dyn[1] = 0.05f * tr; dyn[2] = 0.04f * tr;
                rot[0] = 15.f * tr; rot[2] = 10.f * tr;
            } else if (t < 65.f) {
                // Clonic phase: rhythmic jerking, frequency slows from 6 to 2 Hz
                const float u = (t - 20.f) / 45.f;
                const float f = 6.f - 4.f * u + 0.3f * noise();
                phase_ += kTwoPi * f * dt;
                // Jerk-like waveform: sharp positive pulses (sum of harmonics)
                const float w = sinf(phase_) + 0.4f * sinf(2.f * phase_) + 0.15f * sinf(3.f * phase_);
                const float amp = 1.6f * (0.8f + 0.2f * noise());
                dyn[0] = amp * w; dyn[1] = 0.6f * amp * w; dyn[2] = 0.4f * amp * cosf(phase_);
                rot[0] = 350.f * sinf(phase_ + 0.5f); rot[1] = 200.f * w; rot[2] = 120.f * cosf(phase_);
            } else {
                // Post-ictal: lying still, different posture
                a[0] = -0.30f; a[1] = 0.10f; a[2] = 0.95f;
            }
            break;
        }

        case Scenario::Walking: {
            const float s = sinf(kTwoPi * 0.9f * t), st = sinf(kTwoPi * 1.8f * t);
            dyn[0] = 0.35f * s + 0.15f * st; dyn[1] = 0.12f * st; dyn[2] = 0.10f * s;
            rot[1] = 80.f * cosf(kTwoPi * 0.9f * t);
            break;
        }

        case Scenario::Running: {
            const float s = sinf(kTwoPi * 1.4f * t), h = sinf(kTwoPi * 2.8f * t);
            dyn[0] = 0.9f * s + 0.5f * h; dyn[1] = 0.4f * h; dyn[2] = 0.3f * s;
            rot[1] = 250.f * cosf(kTwoPi * 1.4f * t);
            break;
        }

        case Scenario::BrushTeeth: {
            const bool pause = fmodf(t, 10.f) > 8.f;  // short pauses
            if (!pause) {
                const float f = 4.5f + 0.5f * sinf(kTwoPi * 0.1f * t);
                phase_ += kTwoPi * f * dt;
                const float amp = 0.45f * (0.85f + 0.15f * noise());
                dyn[0] = amp * sinf(phase_); dyn[1] = 0.3f * amp * sinf(phase_);
                rot[2] = 120.f * sinf(phase_ + 0.3f);
            }
            break;
        }

        case Scenario::Applause: {
            if (fmodf(t, 30.f) < 6.f) {
                phase_ += kTwoPi * 4.f * dt;
                const float w = sinf(phase_) + 0.5f * sinf(2.f * phase_);
                dyn[0] = 1.2f * w; dyn[1] = 0.3f * w;
                rot[1] = 150.f * sinf(phase_);
            }
            break;
        }

        case Scenario::Fall: {
            if (t < 3.f) {
                const float s = sinf(kTwoPi * 0.9f * t);
                dyn[0] = 0.35f * s;
            } else if (t < 3.25f) {
                a[0] = 0.05f; a[1] = 0.02f; a[2] = 0.08f;  // free fall (about 30 cm)
                rot[0] = 150.f;
            } else if (t < 3.31f) {
                dyn[0] = 4.5f; dyn[2] = -2.0f;  // impact
                rot[0] = 400.f;
            } else {
                a[0] = 0.95f; a[1] = 0.05f; a[2] = 0.25f;  // lying on the side, still
            }
            break;
        }

        case Scenario::Shaking: {
            phase_ += kTwoPi * 4.f * dt;
            const float w = sinf(phase_);
            dyn[0] = 1.5f * w; dyn[1] = 0.5f * w;
            rot[0] = 300.f * cosf(phase_);
            break;
        }
    }

    for (int i = 0; i < 3; i++) {
        a[i] += dyn[i] + 0.01f * noise();
        g[i] += rot[i] + 1.0f * noise();
        if (a[i] > kAccFullScale) a[i] = kAccFullScale;
        if (a[i] < -kAccFullScale) a[i] = -kAccFullScale;
    }
    n_++;
}

}  // namespace synapsense
