// Synthetic wrist-IMU signals at kFs, used by the host unit tests and by the
// on-device demo mode ("T" command), which replays a simulated tonic-clonic
// seizure through the real processing chain.
#pragma once

#include <stdint.h>

namespace synapsense {

enum class Scenario : uint8_t {
    Rest = 0,      // wrist at rest (sensor noise only)
    Seizure,       // 10 s rest, 10 s tonic, 45 s clonic (6 -> 2 Hz), then post-ictal stillness
    Walking,       // arm swing 0.9 Hz + step impacts
    Running,       // arm swing 1.4 Hz, strong
    BrushTeeth,    // 4-5 Hz moderate rhythmic movement with pauses
    Applause,      // 6 s burst of 4 Hz clapping, then rest
    Fall,          // 3 s walking, 0.25 s free fall, impact, then lying still
    Shaking,       // deliberate vigorous wrist shaking at 4 Hz (looks like a seizure)
};

class SyntheticSignal {
public:
    explicit SyntheticSignal(Scenario s, uint32_t seed = 1);
    // Next sample: acceleration in g (gravity included), angular rate in deg/s.
    void next(float a[3], float g[3]);
    float timeS() const;

private:
    float noise();  // ~uniform(-1, 1)
    Scenario sc_;
    uint32_t n_ = 0;
    uint32_t rng_;
    float phase_ = 0.f;
};

}  // namespace synapsense
