// Staged convulsive-seizure detector (candidate -> confirmation -> two-stage alert).
// Portable C++ (no Arduino / mbed), unit-tested on the host.
//
// Called once per hop (1 s) with the features of the latest 4.9 s window.
// It turns per-window decisions into events using an evidence integrator
// (persistence), hysteresis, a cancellation window and a cooldown.
#pragma once

#include <stdint.h>

#include "features.h"

namespace synapsense {

enum class DetState : uint8_t {
    Monitoring = 0,  // nothing unusual
    Candidate,       // rhythmic high-energy movement seen, collecting evidence
    PreAlert,        // local alert, wearer may cancel within cancelWindowS
    Alert,           // confirmed suspected seizure, event ongoing
    Cancelled,       // wearer cancelled; still watching for continuation
    Cooldown,        // event ended; resumed movement is merged into the same event
};

const char* stateName(DetState s);

enum class DetEventType : uint8_t {
    None = 0,
    PreAlert,        // start of the cancellation window
    Alert,           // confirmed suspected convulsive seizure
    Escalated,       // movement continued long after the wearer cancelled
    Cancelled,       // wearer cancelled the pre-alert
    EventEnd,        // the convulsive movement stopped
    PostEventStill,  // prolonged stillness after an event (consistent with post-ictal phase)
    ImpactStill,     // fall: free fall / impact followed by stillness (from FallDetector)
    LearnDone,       // personal calibration finished
    SeizureFall,     // fall (free fall + impact) during a seizure (from FallDetector)
};

const char* eventName(DetEventType t);

struct DetectorConfig {
    // Candidate stage (per window)
    float scoreThreshold = 65.f;   // window score needed to count as candidate
    float minAccRms = 0.40f;       // g (dynamic acceleration RMS)
    float minFreq = 1.8f;          // Hz
    float maxFreq = 9.0f;          // Hz
    float minPeriodicity = 0.30f;
    float locomotionPenalty = 10.f;  // score threshold raised for 60 s after walking/running
    // Confirmation stage
    float preAlertEvidence = 12.f; // ~8 s of movement (each 4.9 s window overlaps the next)
    float evidenceDecay = 1.0f;    // evidence lost per non-candidate window
    uint16_t cancelWindowS = 10;   // wearer cancellation window
    uint16_t endHoldS = 10;        // no candidate for this long -> event ended
    uint16_t cooldownS = 60;       // after an event, no new alert for this long
    uint16_t escalateS = 30;       // movement continuing this long after cancel -> alert anyway
    // Falls are detected sample by sample by FallDetector (fall.h).
};

struct DetEvent {
    DetEventType type = DetEventType::None;
    uint16_t eventId = 0;
    uint32_t timeS = 0;        // time of this message (s since start)
    uint32_t startS = 0;       // estimated onset of the movement (s)
    uint16_t durationS = 0;    // duration so far / total (s)
    uint8_t confidence = 0;    // 0-100
    float domFreq = 0.f;       // Hz
    float accRms = 0.f;        // g
    float peakAcc = 0.f;       // g
    bool tonicBefore = false;  // a tonic-like (stiffening tremor) phase preceded the jerking
    bool lowQuality = false;   // clipping / poor sensor data during the event
};

class SeizureDetector {
public:
    explicit SeizureDetector(const DetectorConfig& cfg = DetectorConfig());

    // Process the features of one window ending at time tS (seconds).
    // Returns the number of events written to out (at most maxOut).
    int update(const WindowFeatures& f, uint32_t tS, DetEvent* out, int maxOut);

    // Wearer input (button / phone). Returns true if it cancelled a pre-alert.
    bool cancel(uint32_t tS);

    // Build an event record for the current episode (used for wearer cancel / status).
    DetEvent makeEvent(DetEventType t, uint32_t tS) const {
        DetEvent e;
        fill(e, t, tS);
        return e;
    }

    // Personal calibration: record normal activity for durationS seconds; the
    // score threshold is then set just above the highest score observed.
    void startLearning(uint32_t tS, uint32_t durationS);
    bool learning() const { return learnUntilS_ != 0; }

    // Sensitivity 1 (fewer false alarms) .. 3 (more sensitive). Default 2.
    // Resets any threshold learned by startLearning().
    void setSensitivity(int level);
    void setCancelWindow(uint16_t s) { cfg_.cancelWindowS = s; }

    DetState state() const { return state_; }
    float evidence() const { return evidence_; }
    bool lastCandidate() const { return lastCandidate_; }
    const DetectorConfig& config() const { return cfg_; }
    uint16_t eventCount() const { return eventId_; }
    uint32_t preAlertDeadline() const { return deadlineS_; }

private:
    bool isCandidate(const WindowFeatures& f, uint32_t tS);
    void fill(DetEvent& e, DetEventType t, uint32_t tS) const;
    void push(DetEvent* out, int maxOut, int& n, DetEventType t, uint32_t tS);

    DetectorConfig cfg_;
    DetState state_ = DetState::Monitoring;
    float evidence_ = 0.f;
    bool lastCandidate_ = false;
    uint16_t eventId_ = 0;
    uint32_t startS_ = 0, lastCandS_ = 0, deadlineS_ = 0, stateSinceS_ = 0;
    uint32_t cooldownUntilS_ = 0, lastLocoS_ = 0, endS_ = 0;
    bool havePending_ = false;          // event ended, watching for post-event stillness
    uint16_t stillCount_ = 0;
    // Event statistics
    float peakScore_ = 0.f, sumScore_ = 0.f, domFreqSum_ = 0.f, accRmsSum_ = 0.f, peakAcc_ = 0.f;
    uint16_t nCand_ = 0, nLowQ_ = 0;
    // Tonic-phase tracking
    uint16_t tonicRun_ = 0;
    uint32_t lastTonicS_ = 0;
    bool tonicBefore_ = false;
    // Learning
    uint32_t learnUntilS_ = 0;
    float learnMax_ = 0.f;
    float baseThreshold_ = 65.f;
};

}  // namespace synapsense
