// Host unit tests for the detection pipeline (run with: pio test -e native).
// They feed synthetic wrist-IMU scenarios through the same feature
// extraction and state machine that run on the XIAO.
#include <math.h>
#include <unity.h>

#include <vector>

#include "detector.h"
#include "fall.h"
#include "features.h"
#include "fft.h"
#include "synth.h"

using namespace synapsense;

struct RunResult {
    std::vector<DetEvent> events;
    std::vector<WindowFeatures> feats;
};

// Simulate `seconds` of a scenario at kFs; run the detector every kHop samples.
// If cancelAtPreAlert >= 0, the wearer cancels that many seconds after a pre-alert.
static RunResult run(Scenario sc, int seconds, int cancelAtPreAlert = -1,
                     SeizureDetector* external = nullptr) {
    SyntheticSignal sig(sc, 7);
    SeizureDetector local;
    SeizureDetector& det = external ? *external : local;
    RunResult r;
    static float hist[6][kWindow];
    const int total = seconds * (int)kFs;
    int preAlertT = -1;
    for (int i = 0; i < total; i++) {
        float a[3], g[3];
        sig.next(a, g);
        for (int k = 0; k < 3; k++) {
            hist[k][i % kWindow] = a[k];
            hist[3 + k][i % kWindow] = g[k];
        }
        if (i + 1 >= (int)kWindow && (i + 1) % kHop == 0) {
            static float w[6][kWindow];
            for (int k = 0; k < 6; k++)
                for (size_t j = 0; j < kWindow; j++) w[k][j] = hist[k][(i + 1 + j) % kWindow];
            WindowFeatures f = computeFeatures(w[0], w[1], w[2], w[3], w[4], w[5], true);
            r.feats.push_back(f);
            const uint32_t t = (uint32_t)((i + 1) / kFs);
            DetEvent ev[4];
            const int n = det.update(f, t, ev, 4);
            for (int k = 0; k < n; k++) {
                r.events.push_back(ev[k]);
                if (ev[k].type == DetEventType::PreAlert) preAlertT = (int)t;
            }
            if (cancelAtPreAlert >= 0 && preAlertT >= 0 && (int)t == preAlertT + cancelAtPreAlert) {
                if (det.cancel(t)) r.events.push_back(det.makeEvent(DetEventType::Cancelled, t));
            }
        }
    }
    return r;
}

static int count(const RunResult& r, DetEventType t) {
    int c = 0;
    for (const auto& e : r.events) c += e.type == t;
    return c;
}

static const DetEvent* first(const RunResult& r, DetEventType t) {
    for (const auto& e : r.events)
        if (e.type == t) return &e;
    return nullptr;
}

// ---------------------------------------------------------------------------

void test_fft_peak_bin() {
    float re[64], im[64];
    for (int i = 0; i < 64; i++) {
        re[i] = cosf(2.f * (float)M_PI * 5.f * i / 64.f);
        im[i] = 0.f;
    }
    fft(re, im, 64);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 32.f, re[5]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 32.f, re[59]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.f, re[4]);
}

void test_features_dominant_frequency_and_rms() {
    static float ax[kWindow], ay[kWindow], az[kWindow];
    for (size_t i = 0; i < kWindow; i++) {
        ax[i] = 0.5f * sinf(2.f * (float)M_PI * 3.3f * i / kFs);
        ay[i] = 0.f;
        az[i] = 1.f;  // gravity
    }
    WindowFeatures f = computeFeatures(ax, ay, az, nullptr, nullptr, nullptr, false);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 3.3f, f.domFreq);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f / sqrtf(2.f), f.accRms);  // gravity removed
    TEST_ASSERT_TRUE(f.periodicity > 0.9f);
    TEST_ASSERT_TRUE(f.bandRatio > 0.9f);
}

void test_rest_is_still_and_silent() {
    RunResult r = run(Scenario::Rest, 120);
    TEST_ASSERT_EQUAL(0, (int)r.events.size());
    TEST_ASSERT_EQUAL((int)Activity::Still, (int)r.feats.back().activity);
}

void test_tonic_clonic_seizure_is_detected() {
    RunResult r = run(Scenario::Seizure, 130);
    const DetEvent* pre = first(r, DetEventType::PreAlert);
    const DetEvent* alert = first(r, DetEventType::Alert);
    TEST_ASSERT_NOT_NULL(pre);
    TEST_ASSERT_NOT_NULL(alert);
    // Clonic phase starts at t = 20 s; alert within 30 s of it (incl. 10 s cancel window).
    TEST_ASSERT_TRUE(alert->timeS <= 50);
    TEST_ASSERT_TRUE(alert->confidence >= 80);
    TEST_ASSERT_TRUE(alert->tonicBefore);
    TEST_ASSERT_TRUE(alert->domFreq > 2.f && alert->domFreq < 7.f);
    // Exactly one alert for one event, then the end and the post-event stillness.
    TEST_ASSERT_EQUAL(1, count(r, DetEventType::Alert));
    TEST_ASSERT_EQUAL(1, count(r, DetEventType::EventEnd));
    TEST_ASSERT_EQUAL(1, count(r, DetEventType::PostEventStill));
    const DetEvent* end = first(r, DetEventType::EventEnd);
    TEST_ASSERT_TRUE(end->durationS >= 40);
}

void test_walking_no_alert() {
    RunResult r = run(Scenario::Walking, 180);
    TEST_ASSERT_EQUAL(0, count(r, DetEventType::PreAlert));
    TEST_ASSERT_EQUAL((int)Activity::Locomotion, (int)r.feats.back().activity);
}

void test_running_no_alert() {
    RunResult r = run(Scenario::Running, 180);
    TEST_ASSERT_EQUAL(0, count(r, DetEventType::PreAlert));
}

void test_brushing_teeth_no_alert() {
    RunResult r = run(Scenario::BrushTeeth, 180);
    TEST_ASSERT_EQUAL(0, count(r, DetEventType::PreAlert));
}

void test_short_applause_no_alert() {
    RunResult r = run(Scenario::Applause, 20);
    TEST_ASSERT_EQUAL(0, count(r, DetEventType::PreAlert));
}

// Feed a scenario sample by sample to the fall detector; returns the sample
// indices at which a fall was confirmed.
static std::vector<int> falls(Scenario sc, int seconds, FallDetector& fd) {
    SyntheticSignal sig(sc, 7);
    std::vector<int> at;
    for (int i = 0; i < seconds * (int)kFs; i++) {
        float a[3], g[3];
        sig.next(a, g);
        if (fd.update(a[0], a[1], a[2])) at.push_back(i);
    }
    return at;
}

void test_fall_free_fall_impact_stillness() {
    FallDetector fd;
    std::vector<int> at = falls(Scenario::Fall, 40, fd);
    TEST_ASSERT_EQUAL(1, (int)at.size());
    TEST_ASSERT_TRUE(fd.freeFallSeen());
    TEST_ASSERT_TRUE(fd.peakG() > 3.f);
    // reported within 3.5 s of the impact (t = 3.25 s)
    TEST_ASSERT_TRUE(at[0] / kFs < 3.25f + 3.5f);
    // the seizure detector itself does not react to the fall
    RunResult r = run(Scenario::Fall, 40);
    TEST_ASSERT_EQUAL(0, count(r, DetEventType::PreAlert));
}

// Hand-made drop: 0.2 s free fall, soft landing (2 g), then still or picked up.
static int softDrop(bool pickedUp) {
    FallDetector fd;
    int n = 0;
    for (int i = 0; i < 10 * (int)kFs; i++) {
        const float t = i / kFs;
        float m = 1.f;
        if (t >= 2.f && t < 2.2f) m = 0.1f;               // free fall
        else if (t >= 2.2f && t < 2.24f) m = 2.0f;       // soft impact
        else if (pickedUp && t >= 2.5f) m = 1.f + 0.3f * sinf(6.28f * 1.5f * t);  // carried
        if (fd.update(0.f, 0.f, m)) n++;
    }
    return n;
}

void test_soft_drop_detected_and_pickup_ignored() {
    TEST_ASSERT_EQUAL(1, softDrop(false));   // 2 g only: missed by a 3 g impact rule
    TEST_ASSERT_EQUAL(0, softDrop(true));    // picked up right away: no fall message
}

// During a seizure: the convulsions themselves must not look like a fall, but a
// real drop (0.3 s free fall, 3 g impact) while the shaking goes on must.
static int seizureFalls(Scenario sc, int seconds, bool drop) {
    FallDetector fd(seizureFallConfig());
    SyntheticSignal sig(sc, 7);
    int n = 0;
    for (int i = 0; i < seconds * (int)kFs; i++) {
        const float t = i / kFs;
        float a[3], g[3];
        sig.next(a, g);
        if (drop && t >= 5.f && t < 5.3f) a[0] = a[1] = 0.f, a[2] = 0.1f;
        else if (drop && t >= 5.3f && t < 5.34f) a[0] = a[1] = 0.f, a[2] = 3.f;
        if (fd.update(a[0], a[1], a[2])) n++;
    }
    return n;
}

void test_fall_during_seizure() {
    TEST_ASSERT_EQUAL(0, seizureFalls(Scenario::Seizure, 130, false));
    TEST_ASSERT_EQUAL(0, seizureFalls(Scenario::Shaking, 80, false));
    TEST_ASSERT_EQUAL(1, seizureFalls(Scenario::Shaking, 20, true));   // keeps shaking after the impact
}

void test_no_fall_in_daily_activities() {
    const Scenario sc[] = {Scenario::Rest, Scenario::Walking, Scenario::Running, Scenario::BrushTeeth};
    for (Scenario s : sc) {
        FallDetector fd;
        TEST_ASSERT_EQUAL(0, (int)falls(s, 120, fd).size());
    }
}

void test_cancel_suppresses_alert_then_escalates() {
    // Deliberate shaking: the wearer cancels 3 s into the pre-alert. If the
    // movement continues for escalateS (30 s) the alert is sent anyway.
    RunResult r = run(Scenario::Shaking, 80, 3);
    TEST_ASSERT_EQUAL(1, count(r, DetEventType::PreAlert));
    TEST_ASSERT_EQUAL(1, count(r, DetEventType::Cancelled));
    TEST_ASSERT_EQUAL(0, count(r, DetEventType::Alert));
    TEST_ASSERT_EQUAL(1, count(r, DetEventType::Escalated));
    const DetEvent* c = first(r, DetEventType::Cancelled);
    const DetEvent* e = first(r, DetEventType::Escalated);
    TEST_ASSERT_TRUE(e->timeS >= c->timeS + 30);
}

void test_cancel_short_shaking_no_alert() {
    // Shaking that stops right after the wearer cancels: no alert at all.
    SeizureDetector det;
    RunResult r = run(Scenario::Shaking, 22, 2, &det);
    RunResult r2 = run(Scenario::Rest, 60, -1, &det);  // continues with the same detector
    TEST_ASSERT_EQUAL(1, count(r, DetEventType::Cancelled));
    TEST_ASSERT_EQUAL(0, count(r, DetEventType::Alert) + count(r2, DetEventType::Alert) +
                             count(r2, DetEventType::Escalated));
    TEST_ASSERT_EQUAL((int)DetState::Monitoring, (int)det.state());
}

void test_learning_raises_threshold_for_personal_activity() {
    SeizureDetector det;
    det.setSensitivity(3);  // most sensitive: threshold 55
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 55.f, det.config().scoreThreshold);
    det.startLearning(0, 60);
    RunResult r = run(Scenario::BrushTeeth, 70, -1, &det);
    TEST_ASSERT_EQUAL(1, count(r, DetEventType::LearnDone));
    TEST_ASSERT_TRUE(det.config().scoreThreshold > 55.f);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_fft_peak_bin);
    RUN_TEST(test_features_dominant_frequency_and_rms);
    RUN_TEST(test_rest_is_still_and_silent);
    RUN_TEST(test_tonic_clonic_seizure_is_detected);
    RUN_TEST(test_walking_no_alert);
    RUN_TEST(test_running_no_alert);
    RUN_TEST(test_brushing_teeth_no_alert);
    RUN_TEST(test_short_applause_no_alert);
    RUN_TEST(test_fall_free_fall_impact_stillness);
    RUN_TEST(test_soft_drop_detected_and_pickup_ignored);
    RUN_TEST(test_no_fall_in_daily_activities);
    RUN_TEST(test_fall_during_seizure);
    RUN_TEST(test_cancel_suppresses_alert_then_escalates);
    RUN_TEST(test_cancel_short_shaking_no_alert);
    RUN_TEST(test_learning_raises_threshold_for_personal_activity);
    return UNITY_END();
}
