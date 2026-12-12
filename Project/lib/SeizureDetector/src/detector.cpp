#include "detector.h"

namespace synapsense {

const char* stateName(DetState s) {
    switch (s) {
        case DetState::Monitoring: return "MONITORING";
        case DetState::Candidate: return "CANDIDATE";
        case DetState::PreAlert: return "PRE-ALERT";
        case DetState::Alert: return "ALERT";
        case DetState::Cancelled: return "CANCELLED";
        case DetState::Cooldown: return "COOLDOWN";
    }
    return "?";
}

const char* eventName(DetEventType t) {
    switch (t) {
        case DetEventType::None: return "NONE";
        case DetEventType::PreAlert: return "PRE_ALERT";
        case DetEventType::Alert: return "ALERT";
        case DetEventType::Escalated: return "ESCALATED";
        case DetEventType::Cancelled: return "CANCELLED";
        case DetEventType::EventEnd: return "EVENT_END";
        case DetEventType::PostEventStill: return "POST_EVENT_STILL";
        case DetEventType::ImpactStill: return "IMPACT_STILL";
        case DetEventType::LearnDone: return "LEARN_DONE";
        case DetEventType::SeizureFall: return "SEIZURE_FALL";
    }
    return "?";
}

SeizureDetector::SeizureDetector(const DetectorConfig& cfg) : cfg_(cfg), baseThreshold_(cfg.scoreThreshold) {}

void SeizureDetector::setSensitivity(int level) {
    const float thr = level <= 1 ? 75.f : (level >= 3 ? 55.f : 65.f);
    baseThreshold_ = thr;
    cfg_.scoreThreshold = thr;
}

void SeizureDetector::startLearning(uint32_t tS, uint32_t durationS) {
    learnUntilS_ = tS + durationS;
    learnMax_ = 0.f;
}

bool SeizureDetector::isCandidate(const WindowFeatures& f, uint32_t tS) {
    float thr = cfg_.scoreThreshold;
    // Activity-aware context: after walking/running, require a stronger pattern
    // (but do not suppress detection completely).
    if (lastLocoS_ != 0 && tS - lastLocoS_ < 60) thr += cfg_.locomotionPenalty;
    return f.score >= thr && f.accRms >= cfg_.minAccRms && f.domFreq >= cfg_.minFreq &&
           f.domFreq <= cfg_.maxFreq && f.periodicity >= cfg_.minPeriodicity;
}

void SeizureDetector::fill(DetEvent& e, DetEventType t, uint32_t tS) const {
    e.type = t;
    e.eventId = eventId_;
    e.timeS = tS;
    e.startS = startS_;
    e.durationS = (uint16_t)(lastCandS_ > startS_ ? lastCandS_ - startS_ : 0);
    if (nCand_ > 0) {
        float conf = sumScore_ / nCand_;
        conf += nCand_ / 3.f > 10.f ? 10.f : nCand_ / 3.f;  // persistence bonus
        if (tonicBefore_) conf += 5.f;                     // tonic -> clonic sequence bonus
        if (conf > 99.f) conf = 99.f;
        e.confidence = (uint8_t)conf;
        e.domFreq = domFreqSum_ / nCand_;
        e.accRms = accRmsSum_ / nCand_;
    }
    e.peakAcc = peakAcc_;
    e.tonicBefore = tonicBefore_;
    e.lowQuality = nCand_ > 0 && nLowQ_ * 3 > nCand_;
}

void SeizureDetector::push(DetEvent* out, int maxOut, int& n, DetEventType t, uint32_t tS) {
    if (n < maxOut) fill(out[n++], t, tS);
}

int SeizureDetector::update(const WindowFeatures& f, uint32_t tS, DetEvent* out, int maxOut) {
    int n = 0;

    if (f.activity == Activity::Locomotion) lastLocoS_ = tS;

    // Tonic phase: sustained small, fast (8-20 Hz) tremor without gross movement.
    const bool tonicLike = f.tremorRatio > 0.45f && f.accRms > 0.02f && f.accRms < 0.35f;
    tonicRun_ = tonicLike ? tonicRun_ + 1 : 0;
    if (tonicRun_ >= 3) lastTonicS_ = tS;

    // Personal calibration
    if (learnUntilS_ != 0) {
        if (f.score > learnMax_) learnMax_ = f.score;
        if (tS >= learnUntilS_) {
            float thr = learnMax_ + 5.f;
            if (thr < baseThreshold_) thr = baseThreshold_;
            if (thr > 90.f) thr = 90.f;
            cfg_.scoreThreshold = thr;
            learnUntilS_ = 0;
            if (n < maxOut) {
                out[n] = DetEvent();
                out[n].type = DetEventType::LearnDone;
                out[n].timeS = tS;
                out[n].confidence = (uint8_t)thr;  // new threshold
                n++;
            }
        }
    }

    const bool cand = isCandidate(f, tS);
    lastCandidate_ = cand;

    if (cand) {
        if (state_ == DetState::Monitoring) {
            // New candidate episode: reset statistics, estimate onset.
            state_ = DetState::Candidate;
            stateSinceS_ = tS;
            const uint32_t win = (uint32_t)(kWindow / kFs);
            startS_ = tS > win ? tS - win : 0;
            peakScore_ = sumScore_ = domFreqSum_ = accRmsSum_ = peakAcc_ = 0.f;
            nCand_ = nLowQ_ = 0;
            tonicBefore_ = lastTonicS_ != 0 && tS - lastTonicS_ <= 30;
        }
        evidence_ += 1.f;
        if (tonicBefore_) evidence_ += 0.25f;
        lastCandS_ = tS;
        nCand_++;
        sumScore_ += f.score;
        if (f.score > peakScore_) peakScore_ = f.score;
        domFreqSum_ += f.domFreq;
        accRmsSum_ += f.accRms;
        if (f.accPeak > peakAcc_) peakAcc_ = f.accPeak;
        if (f.satFrac > 0.2f) nLowQ_++;
    } else {
        evidence_ -= cfg_.evidenceDecay;
        if (evidence_ < 0.f) evidence_ = 0.f;
    }

    switch (state_) {
        case DetState::Monitoring:
            break;
        case DetState::Candidate:
            if (evidence_ >= cfg_.preAlertEvidence) {
                eventId_++;
                state_ = DetState::PreAlert;
                stateSinceS_ = tS;
                deadlineS_ = tS + cfg_.cancelWindowS;
                push(out, maxOut, n, DetEventType::PreAlert, tS);
            } else if (evidence_ <= 0.f) {
                state_ = DetState::Monitoring;
            }
            break;
        case DetState::PreAlert:
            // No response from the wearer is required: the alert is sent unless cancelled.
            if (tS >= deadlineS_) {
                state_ = DetState::Alert;
                stateSinceS_ = tS;
                push(out, maxOut, n, DetEventType::Alert, tS);
            }
            break;
        case DetState::Alert:
            if (tS - lastCandS_ >= cfg_.endHoldS) {
                push(out, maxOut, n, DetEventType::EventEnd, tS);
                state_ = DetState::Cooldown;
                stateSinceS_ = tS;
                cooldownUntilS_ = tS + cfg_.cooldownS;
                havePending_ = true;
                endS_ = tS;
                stillCount_ = 0;
            }
            break;
        case DetState::Cancelled:
            if (cand && tS - stateSinceS_ >= cfg_.escalateS) {
                // Movement kept going long after the wearer cancelled: alert anyway.
                state_ = DetState::Alert;
                stateSinceS_ = tS;
                push(out, maxOut, n, DetEventType::Escalated, tS);
            } else if (tS - lastCandS_ >= cfg_.endHoldS) {
                state_ = DetState::Monitoring;
                evidence_ = 0.f;
            }
            break;
        case DetState::Cooldown:
            if (cand && evidence_ >= cfg_.preAlertEvidence) {
                // Same event resumed: merge, do not send a second alert (hysteresis).
                state_ = DetState::Alert;
                stateSinceS_ = tS;
                havePending_ = false;
            } else if (tS >= cooldownUntilS_ && !cand) {
                state_ = DetState::Monitoring;
                evidence_ = 0.f;
            }
            break;
    }

    // Post-event stillness (informational, consistent with a post-ictal phase).
    if (havePending_) {
        stillCount_ = f.activity == Activity::Still ? stillCount_ + 1 : 0;
        if (stillCount_ >= 30) {
            push(out, maxOut, n, DetEventType::PostEventStill, tS);
            havePending_ = false;
        } else if (tS - endS_ > 180) {
            havePending_ = false;
        }
    }

    return n;
}

bool SeizureDetector::cancel(uint32_t tS) {
    if (state_ != DetState::PreAlert) return false;
    state_ = DetState::Cancelled;
    stateSinceS_ = tS;
    return true;
}

}  // namespace synapsense
