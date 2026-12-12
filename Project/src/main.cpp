// SynapSense - wrist-worn convulsive (tonic-clonic) seizure detector
// Seeed Studio XIAO nRF52840 Sense, Arduino framework on Mbed OS.
//
// Architecture
//   IMU FIFO watermark (INT1, 1/s) --ISR--> EventFlags --> sensor thread
//   sensor thread: read FIFO -> ring buffer (19.7 s) -> features (4.9 s window,
//                  1 s hop) -> detector state machine -> Mail queue
//   main thread  : BLE (ArduinoBLE), serial console, LEDs, button, battery
//
// Educational prototype - NOT a medical device.
#include <Arduino.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "battery.h"
#include "ble_link.h"
#include "config.h"
#include "detector.h"
#include "fall.h"
#include "features.h"
#include "imu.h"
#include "leds.h"
#include "sample_ring.h"
#include "synth.h"

using namespace synapsense;
using namespace std::chrono_literals;

// ---------------------------------------------------------------------------
// Shared objects
// ---------------------------------------------------------------------------
enum Fault : uint8_t {
    FAULT_NONE = 0,
    FAULT_IMU_INIT,     // IMU did not answer at start-up
    FAULT_IMU_DROPOUT,  // no data from the IMU (re-initialised)
    FAULT_OVERRUN,      // FIFO overflow: samples lost
    FAULT_CLIPPING,     // sensor saturated during strong movement
    FAULT_LOW_BATTERY,
    FAULT_NOT_WORN,     // no movement at all for a long time
    FAULT_BLE,          // BLE stack failed to start
    INFO_IMU_OK,        // IMU recovered
    INFO_BATTERY_OK,
};

enum MsgKind : uint8_t { MSG_EVENT, MSG_FAULT, MSG_FEATURES, MSG_RAW };

struct OutMsg {
    MsgKind kind;
    bool demo;
    uint8_t fault;
    uint32_t tS;
    uint32_t rawStart, rawCount;   // MSG_RAW: ring indices to print
    DetEvent ev;
    WindowFeatures f;
};

static Imu imu(PIN_IMU_SDA, PIN_IMU_SCL, PIN_IMU_POWER);
static mbed::InterruptIn imuInt(PIN_IMU_INT1);
static mbed::InterruptIn button(PIN_BUTTON, PullUp);
static mbed::DigitalOut micPower(PIN_MIC_POWER, 0);
static Leds leds(PIN_LED_RED, PIN_LED_GREEN, PIN_LED_BLUE);

static rtos::EventFlags flags;
constexpr uint32_t FLAG_FIFO = 1u << 0;
constexpr uint32_t FLAG_BUTTON = 1u << 1;

static rtos::Thread sensorThread(osPriorityAboveNormal, 8 * 1024, nullptr, "sensor");
static rtos::Mutex dataMutex;                 // protects ring, snapshot, detector
static rtos::Mail<OutMsg, 16> outbox;         // sensor thread -> main thread

static SampleRing<RING_SAMPLES> ring;         // real-time data window
static RawSample snapshot[RING_SAMPLES];      // data saved at the last alert
static uint32_t snapshotCount = 0;
static uint16_t snapshotEvent = 0;
static SeizureDetector detector;

// Written by the sensor thread, read by the main thread
static volatile uint32_t g_sampleTimeS = 0;
static volatile uint32_t g_heartbeatMs = 0;
static volatile uint8_t g_activity = 0;
static volatile float g_accRms = 0.f;
static volatile float g_domFreq = 0.f;
static volatile bool g_imuOk = false;
// Written by the main thread, read by the sensor thread
static volatile bool g_streamRaw = false;
static volatile bool g_printFeatures = false;
static volatile bool g_demoRequest = false;
static volatile bool g_demoActive = false;

static uint32_t nowMs() {
    return (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
               rtos::Kernel::Clock::now().time_since_epoch()).count();
}

// ---------------------------------------------------------------------------
// Interrupt handlers (keep them minimal: just signal a thread)
// ---------------------------------------------------------------------------
static void onImuWatermark() { flags.set(FLAG_FIFO); }
static void onButton() { flags.set(FLAG_BUTTON); }

// ---------------------------------------------------------------------------
// Sensor thread
// ---------------------------------------------------------------------------
static void post(const OutMsg& m) {
    OutMsg* p = outbox.try_alloc();
    if (p) {
        *p = m;
        outbox.put(p);
    }
}

static void postFault(uint8_t code, uint32_t tS) {
    OutMsg m = {};
    m.kind = MSG_FAULT;
    m.fault = code;
    m.tS = tS;
    post(m);
}

static float s_win[6][kWindow];

// Run features + detector on the window that ends `endOffset` samples before the newest one.
static void processWindow(uint32_t endOffset) {
    bool gyroValid = true;
    dataMutex.lock();
    const uint32_t endTotal = ring.total() - endOffset;
    for (uint32_t i = 0; i < kWindow; i++) {
        const RawSample& s = ring.recent(kWindow + endOffset, i);
        for (int k = 0; k < 3; k++) {
            s_win[k][i] = s.a[k] * kAccLsbToG;
            s_win[3 + k][i] = s.g[k] * kGyroLsbToDps;
        }
        gyroValid = gyroValid && s.gyroValid;
    }
    dataMutex.unlock();

    const WindowFeatures f =
        computeFeatures(s_win[0], s_win[1], s_win[2], s_win[3], s_win[4], s_win[5], gyroValid);
    const uint32_t tS = endTotal / (uint32_t)kFs;
    g_sampleTimeS = tS;
    g_activity = (uint8_t)f.activity;
    g_accRms = f.accRms;
    g_domFreq = f.accRms >= 0.03f ? f.domFreq : 0.f;   // no frequency while still

    DetEvent ev[4];
    dataMutex.lock();
    const int n = detector.update(f, tS, ev, 4);
    for (int i = 0; i < n; i++) {
        if (ev[i].type == DetEventType::Alert || ev[i].type == DetEventType::Escalated) {
            // Save the raw sensor data around the event for later review.
            snapshotCount = ring.size();
            ring.copyLast(snapshot, snapshotCount);
            snapshotEvent = ev[i].eventId;
        }
    }
    dataMutex.unlock();

    for (int i = 0; i < n; i++) {
        OutMsg m = {};
        m.kind = MSG_EVENT;
        m.demo = g_demoActive;
        m.tS = tS;
        m.ev = ev[i];
        post(m);
    }

    // Sensor-quality context checks (reported separately from seizure alerts)
    static uint32_t stillWindows = 0, lastClipS = 0;
    stillWindows = f.accRms < NOT_WORN_RMS_G ? stillWindows + 1 : 0;
    if (stillWindows == NOT_WORN_S) postFault(FAULT_NOT_WORN, tS);
    if (f.satFrac > 0.2f && tS - lastClipS > 60) {
        lastClipS = tS;
        postFault(FAULT_CLIPPING, tS);
    }

    if (g_printFeatures) {
        OutMsg m = {};
        m.kind = MSG_FEATURES;
        m.tS = tS;
        m.f = f;
        post(m);
    }
}

// Convert a synthetic sample (demo mode) into raw IMU units.
static void synthToRaw(SyntheticSignal& sig, RawSample& r) {
    float a[3], g[3];
    sig.next(a, g);
    for (int k = 0; k < 3; k++) {
        r.a[k] = (int16_t)lrintf(a[k] / kAccLsbToG);
        float gv = g[k] / kGyroLsbToDps;
        r.g[k] = (int16_t)(gv > 32767.f ? 32767 : (gv < -32768.f ? -32768 : lrintf(gv)));
    }
    r.gyroValid = 1;
}

static void sensorTask() {
    static RawSample batch[160];
    static FallDetector fall;                             // normal: fall followed by stillness
    static FallDetector seizureFall(seizureFallConfig()); // during a seizure: long free fall + impact
    static SyntheticSignal demoSignal(Scenario::Seizure);
    uint32_t demoSamplesLeft = 0;

    // If the IMU does not answer, report the fault and keep retrying every 10 s.
    // Meanwhile the demo source (T command) can still drive the whole chain.
    uint32_t lastInitTry = nowMs();
    g_imuOk = imu.begin();
    if (!g_imuOk) postFault(FAULT_IMU_INIT, 0);
    imuInt.rise(onImuWatermark);

    uint32_t lastDataMs = nowMs(), lastMotionMs = nowMs(), lastOverrunMs = 0;
    uint32_t pending = 0;   // samples not yet covered by a processed window

    while (true) {
        // Sleep until the FIFO watermark interrupt (or poll after a timeout,
        // in case an edge was missed).
        flags.wait_any(FLAG_FIFO, g_imuOk ? FIFO_TIMEOUT_MS : 1000);
        g_heartbeatMs = nowMs();

        bool overrun = false;
        int n;
        const uint32_t now = nowMs();
        if (!g_imuOk) {
            if (now - lastInitTry > 10000) {
                lastInitTry = now;
                g_imuOk = imu.begin();
                // Report recovery at once; repeat the fault only every 10 minutes.
                static uint32_t lastFaultMs = 0;
                if (g_imuOk) {
                    postFault(INFO_IMU_OK, g_sampleTimeS);
                } else if (now - lastFaultMs > 600000) {
                    lastFaultMs = now;
                    postFault(FAULT_IMU_INIT, g_sampleTimeS);
                }
                lastDataMs = now;
            }
            if (!g_imuOk && !g_demoRequest && demoSamplesLeft == 0) continue;
            if (!g_imuOk) {
                // No sensor: generate one second of (demo) samples per loop.
                n = (int)kHop;
                memset(batch, 0, sizeof(RawSample) * n);
            }
        }
        if (g_imuOk) n = imu.readFifo(batch, 160, &overrun);
        if (g_imuOk && (n < 0 || (n == 0 && now - lastDataMs > 3000))) {
            // Sensor fault: report it and re-initialise the IMU.
            g_imuOk = false;
            postFault(FAULT_IMU_DROPOUT, g_sampleTimeS);
            imu.powerDown();
            rtos::ThisThread::sleep_for(100ms);
            if (imu.begin()) {
                g_imuOk = true;
                postFault(INFO_IMU_OK, g_sampleTimeS);
            }
            lastDataMs = nowMs();
            continue;
        }
        if (n == 0) continue;
        lastDataMs = now;
        if (overrun && now - lastOverrunMs > 60000) {
            lastOverrunMs = now;
            postFault(FAULT_OVERRUN, g_sampleTimeS);
        }

        // Demo mode: replace the measured samples by a simulated tonic-clonic seizure.
        if (g_demoRequest) {
            g_demoRequest = false;
            demoSignal = SyntheticSignal(Scenario::Seizure, nowMs());
            demoSamplesLeft = (uint32_t)(130 * kFs);
            g_demoActive = true;
        }
        if (demoSamplesLeft > 0) {
            for (int i = 0; i < n && demoSamplesLeft > 0; i++, demoSamplesLeft--) synthToRaw(demoSignal, batch[i]);
            if (demoSamplesLeft == 0) g_demoActive = false;
        }

        // Movement in this batch -> power the gyroscope only when needed.
        float mean[3] = {0, 0, 0}, var = 0.f;
        for (int i = 0; i < n; i++)
            for (int k = 0; k < 3; k++) mean[k] += batch[i].a[k];
        for (int k = 0; k < 3; k++) mean[k] /= n;
        for (int i = 0; i < n; i++)
            for (int k = 0; k < 3; k++) {
                const float d = batch[i].a[k] - mean[k];
                var += d * d;
            }
        const float motionG = sqrtf(var / n) * kAccLsbToG;

        dataMutex.lock();
        const uint32_t rawStart = ring.total();
        for (int i = 0; i < n; i++) ring.push(batch[i]);
        dataMutex.unlock();
        pending += n;

        // Fall detection on every sample. Outside a seizure: free fall / impact -> stillness.
        // During a seizure (any state other than Monitoring) the wearer keeps moving, so the
        // stricter seizureFall detector reports right after the impact instead.
        for (int i = 0; i < n; i++) {
            const RawSample& s = batch[i];
            const float ax = s.a[0] * kAccLsbToG, ay = s.a[1] * kAccLsbToG, az = s.a[2] * kAccLsbToG;
            const bool normalHit = fall.update(ax, ay, az);
            const bool seizureHit = seizureFall.update(ax, ay, az);
            if (!normalHit && !seizureHit) continue;
            dataMutex.lock();
            const bool convulsive = detector.state() != DetState::Monitoring;
            const uint16_t eventId = detector.eventCount();   // id of the current event
            dataMutex.unlock();
            if (convulsive ? !seizureHit : !normalHit) continue;
            const FallDetector& d = convulsive ? seizureFall : fall;
            OutMsg m = {};
            m.kind = MSG_EVENT;
            m.demo = g_demoActive;
            m.ev.type = convulsive ? DetEventType::SeizureFall : DetEventType::ImpactStill;
            m.ev.eventId = convulsive ? eventId : 0;
            m.ev.timeS = (rawStart + i) / (uint32_t)kFs;
            m.ev.startS = (d.impactSample() - 1) / (uint32_t)kFs;   // fed with every ring sample
            m.ev.peakAcc = d.peakG();
            m.ev.confidence = d.freeFallSeen() ? 1 : 0;   // 1 = free-fall phase seen
            post(m);
        }

        if (g_streamRaw) {
            OutMsg m = {};
            m.kind = MSG_RAW;
            m.rawStart = rawStart;
            m.rawCount = n;
            post(m);
        }

        if (motionG > MOTION_ON_G || demoSamplesLeft > 0) lastMotionMs = now;
        if (!g_imuOk) {
            // no sensor: nothing to configure
        } else if (!imu.gyroOn() && motionG > MOTION_ON_G) {
            imu.setGyro(true);
        } else if (imu.gyroOn() && now - lastMotionMs > GYRO_IDLE_OFF_S * 1000u) {
            imu.setGyro(false);
        }

        // One detector update per hop (1 s of new data).
        while (pending >= kHop) {
            pending -= kHop;
            if (ring.total() >= kWindow + pending) processWindow(pending);
        }
    }
}

// ---------------------------------------------------------------------------
// Main thread: BLE, console, LEDs, battery
// ---------------------------------------------------------------------------
struct EventLog {
    DetEvent ev;
    bool demo;
};
static EventLog eventLog[8];
static int eventLogCount = 0;
static BatteryStatus battery = {0.f, 0, false, false};
static bool lowBattery = false;
static bool alertActive = false;

static void fmtTime(uint32_t s, char* out, size_t n) {
    snprintf(out, n, "%02lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60),
             (unsigned long)(s % 60));
}

static void console(const char* text) {
    if (Serial) Serial.println(text);
}

// Send a text line to the phone and the serial console.
static void notify(const char* text) {
    console(text);
    ble.sendText(text);
}

// Short event text for the Event characteristic (one line in nRF Connect).
static void shortEvent(const char* text, bool demo) {
    char buf[48];
    snprintf(buf, sizeof buf, "%s%s", demo ? "DEMO: " : "", text);
    ble.sendEvent(buf);
}

static void sendRecord(uint8_t type, const DetEvent* ev, bool demo) {
    AlertRecord r = {};
    r.type = type;
    r.state = (uint8_t)detector.state();
    r.uptimeS = nowMs() / 1000;
    if (ev) {
        r.eventId = ev->eventId;
        r.onsetS = ev->startS;
        r.durationS = ev->durationS;
        r.confidence = ev->confidence;
        r.freqX10 = (uint8_t)(ev->domFreq * 10.f + 0.5f);
        r.accRmsMg = (uint16_t)(ev->accRms * 1000.f);
        r.flags = (ev->tonicBefore ? 1 : 0) | (ev->lowQuality ? 2 : 0);
    }
    r.flags |= demo ? 4 : 0;
    r.battery = battery.percent;
    ble.sendAlert(r);
}

static LedPattern idlePattern() {
    if (detector.learning()) return LedPattern::Learning;
    return ble.connected() ? LedPattern::IdleConnected : LedPattern::Idle;
}

static void handleEvent(const OutMsg& m) {
    const DetEvent& e = m.ev;
    char t0[12], buf[200], sh[40];
    fmtTime(e.startS, t0, sizeof t0);
    const char* tag = m.demo ? "[DEMO] " : "";

    switch (e.type) {
        case DetEventType::PreAlert:
            snprintf(buf, sizeof buf,
                     "%sPRE-ALERT #%u: rhythmic shaking %.1f Hz for %u s. Send C within %u s to cancel.",
                     tag, e.eventId, e.domFreq, e.durationS, detector.config().cancelWindowS);
            snprintf(sh, sizeof sh, "PRE-ALERT %.1fHz, C=cancel", e.domFreq);
            leds.play(LedPattern::PreAlert);
            break;
        case DetEventType::Alert:
        case DetEventType::Escalated:
            snprintf(buf, sizeof buf,
                     "%s!! SEIZURE ALERT #%u%s !! since %s, %u s, %.1f Hz, %.2f g, confidence %u%%%s. Battery %u%%",
                     tag, e.eventId, e.type == DetEventType::Escalated ? " (again)" : "", t0, e.durationS,
                     e.domFreq, e.accRms, e.confidence, e.tonicBefore ? ", tonic" : "", battery.percent);
            if (e.type == DetEventType::Escalated)
                snprintf(sh, sizeof sh, "SEIZURE CONTINUES! %us", e.durationS);
            else
                snprintf(sh, sizeof sh, "SEIZURE ALERT! %.1fHz %u%%", e.domFreq, e.confidence);
            leds.play(LedPattern::Alert);
            alertActive = true;
            break;
        case DetEventType::Cancelled:
            snprintf(buf, sizeof buf, "%sPre-alert #%u cancelled by the wearer.", tag, e.eventId);
            snprintf(sh, sizeof sh, "PRE-ALERT CANCELLED");
            leds.play(LedPattern::Cancelled);
            break;
        case DetEventType::EventEnd:
            snprintf(buf, sizeof buf, "%sEvent #%u ended: %u s of shaking, peak %.1f g, confidence %u%%.",
                     tag, e.eventId, e.durationS, e.peakAcc, e.confidence);
            snprintf(sh, sizeof sh, "SEIZURE ENDED, lasted %us", e.durationS);
            if (!alertActive) leds.play(idlePattern());
            break;
        case DetEventType::PostEventStill:
            snprintf(buf, sizeof buf, "%sEvent #%u: no movement for 30 s after it. Check on the wearer.",
                     tag, e.eventId);
            snprintf(sh, sizeof sh, "NO MOVEMENT, CHECK WEARER");
            break;
        case DetEventType::ImpactStill:
            snprintf(buf, sizeof buf, "%sPossible fall at %s: %simpact %.1f g, then no movement. Check on the wearer.",
                     tag, t0, e.confidence ? "free fall, " : "", e.peakAcc);
            snprintf(sh, sizeof sh, "POSSIBLE FALL, %.1fg", e.peakAcc);
            leds.play(LedPattern::Fault);
            break;
        case DetEventType::SeizureFall:
            snprintf(buf, sizeof buf, "%s!! FALL DURING SEIZURE !! at %s: free fall, impact %.1f g. Check for injury.",
                     tag, t0, e.peakAcc);
            snprintf(sh, sizeof sh, "FALL DURING SEIZURE, %.1fg", e.peakAcc);
            leds.play(LedPattern::Alert);
            break;
        case DetEventType::LearnDone:
            snprintf(buf, sizeof buf, "Personal calibration done: score threshold now %u.", e.confidence);
            snprintf(sh, sizeof sh, "CALIBRATION DONE");
            leds.play(idlePattern());
            break;
        default:
            return;
    }
    notify(buf);
    shortEvent(sh, m.demo);
    sendRecord((uint8_t)e.type, &e, m.demo);

    if (e.type == DetEventType::Alert || e.type == DetEventType::Escalated) {
        // Each notification fits in one BLE packet, so a phone showing only the last value still reads it whole.
        snprintf(buf, sizeof buf, "!! SEIZURE #%u - WHAT TO DO !! Go to the wearer, turn them on their side, time it.",
                 e.eventId);
        notify(buf);
        snprintf(buf, sizeof buf, "!! SEIZURE #%u !! Call 911 if over 5 min or no recovery. Send C to acknowledge.",
                 e.eventId);
        notify(buf);
        eventLog[eventLogCount % 8] = {e, m.demo};
        eventLogCount++;
    } else if (e.type == DetEventType::EventEnd && eventLogCount > 0) {
        EventLog& last = eventLog[(eventLogCount - 1) % 8];
        if (last.ev.eventId == e.eventId) last.ev = e;   // final duration / statistics
    }
}

static void handleFault(uint8_t code) {
    const char* text = nullptr;
    const char* sh = nullptr;
    switch (code) {
        case FAULT_IMU_INIT: {
            static char t[80];
            snprintf(t, sizeof t, "DEVICE FAULT: motion sensor not responding (id 0x%02X, retrying).", imu.lastWhoAmI());
            text = t;
            sh = "SENSOR FAULT";
            break;
        }
        case FAULT_IMU_DROPOUT: text = "DEVICE FAULT: motion data stopped, sensor restarted."; sh = "SENSOR RESTARTED"; break;
        case FAULT_OVERRUN: text = "DEVICE WARNING: motion data overrun, samples lost."; sh = "DATA OVERRUN"; break;
        case FAULT_CLIPPING: text = "DEVICE WARNING: sensor saturated (very strong movement)."; sh = "SENSOR SATURATED"; break;
        case FAULT_LOW_BATTERY: text = "DEVICE WARNING: low battery, please charge."; sh = "LOW BATTERY, CHARGE"; break;
        case FAULT_NOT_WORN: text = "DEVICE WARNING: no movement for 30 min. Is the device worn?"; sh = "NOT WORN?"; break;
        case FAULT_BLE: text = "DEVICE FAULT: Bluetooth failed to start."; sh = "BLUETOOTH FAULT"; break;
        case INFO_IMU_OK: text = "Motion sensor OK again."; sh = "SENSOR OK"; break;
        case INFO_BATTERY_OK: text = "Battery OK."; sh = "BATTERY OK"; break;
        default: return;
    }
    notify(text);
    shortEvent(sh, false);
    if (code < INFO_IMU_OK) {
        sendRecord(0x80 | code, nullptr, false);
        if (!alertActive && detector.state() == DetState::Monitoring) leds.play(LedPattern::Fault);
    }
}

static void statusText(char* buf, size_t n) {
    dataMutex.lock();
    const DetState st = detector.state();
    const uint16_t events = detector.eventCount();
    dataMutex.unlock();
    char up[12];
    fmtTime(nowMs() / 1000, up, sizeof up);
    snprintf(buf, n, "%s %s %.2fg | bat %u%% %.2fV%s | gyro %s | ev %u | up %s", stateName(st),
             activityName((Activity)g_activity), (double)g_accRms, battery.percent, battery.volts,
             battery.charging ? " chg" : "", imu.gyroOn() ? "on" : "off", events, up);
}

// Live status line, e.g. "IDLE 12mg 0.0Hz 91%".
static void liveStatus(char* buf, size_t n) {
    dataMutex.lock();
    const DetState st = detector.state();
    dataMutex.unlock();
    const char* name = st == DetState::Monitoring ? "IDLE" : stateName(st);
    snprintf(buf, n, "%s %umg %.1fHz %u%%", name, (unsigned)(g_accRms * 1000.f + 0.5f), (double)g_domFreq,
             battery.percent);
}

static void wearerInput(const char* source) {
    dataMutex.lock();
    const uint32_t t = g_sampleTimeS;
    const bool cancelled = detector.cancel(t);
    const DetEvent ev = detector.makeEvent(DetEventType::Cancelled, t);
    dataMutex.unlock();
    if (cancelled) {
        OutMsg m = {};
        m.kind = MSG_EVENT;
        m.demo = g_demoActive;
        m.ev = ev;
        handleEvent(m);
    } else if (alertActive) {
        alertActive = false;
        char buf[60];
        snprintf(buf, sizeof buf, "Alert acknowledged (%s).", source);
        notify(buf);
        shortEvent("ALERT ACKNOWLEDGED", false);
        leds.play(idlePattern());
    }
}

static void printHelp() {
    notify("Commands: C cancel/ack | S status | E events | T demo seizure | L<min> learn");
    notify("Y<1-3> sensitivity | W<s> cancel window | X restart | USB only: F features, R raw, D dump");
}

static void handleCommand(char* cmd, const char* source) {
    while (*cmd == ' ') cmd++;
    for (char* p = cmd; *p; p++)
        if (*p == '\r' || *p == '\n') *p = 0;
    if (!*cmd) return;
    char buf[200];
    const char c = (char)toupper(cmd[0]);
    const int arg = atoi(cmd + 1);
    switch (c) {
        case 'C':
        case 'A':
            wearerInput(source);
            break;
        case 'S':
            statusText(buf, sizeof buf);
            notify(buf);
            break;
        case 'E':
            if (eventLogCount == 0) notify("No events recorded.");
            for (int i = eventLogCount > 8 ? eventLogCount - 8 : 0; i < eventLogCount; i++) {
                const EventLog& l = eventLog[i % 8];
                char t0[12];
                fmtTime(l.ev.startS, t0, sizeof t0);
                snprintf(buf, sizeof buf, "%sEvent #%u at %s: %u s, %.1f Hz, %.2f g, conf %u%%", l.demo ? "[DEMO] " : "",
                         l.ev.eventId, t0, l.ev.durationS, l.ev.domFreq, l.ev.accRms, l.ev.confidence);
                notify(buf);
            }
            break;
        case 'T':
            g_demoRequest = true;
            notify("[DEMO] Simulated seizure starts now (130 s of simulated motion).");
            break;
        case 'L': {
            const int minutes = arg > 0 ? arg : 10;
            dataMutex.lock();
            detector.startLearning(g_sampleTimeS, minutes * 60);
            dataMutex.unlock();
            snprintf(buf, sizeof buf, "Personal calibration: do normal activities for %d min.", minutes);
            notify(buf);
            leds.play(LedPattern::Learning);
            break;
        }
        case 'Y':
            dataMutex.lock();
            detector.setSensitivity(arg);
            dataMutex.unlock();
            snprintf(buf, sizeof buf, "Sensitivity %d: score threshold %.0f.", arg < 1 ? 1 : (arg > 3 ? 3 : arg),
                     detector.config().scoreThreshold);
            notify(buf);
            break;
        case 'W':
            if (arg >= 3 && arg <= 60) {
                dataMutex.lock();
                detector.setCancelWindow((uint16_t)arg);
                dataMutex.unlock();
                snprintf(buf, sizeof buf, "Cancel window set to %d s.", arg);
            } else {
                snprintf(buf, sizeof buf, "Cancel window must be 3-60 s.");
            }
            notify(buf);
            break;
        case 'X':
            // Restart the whole device (phone "Restart" button). The phone reconnects by itself.
            notify("Restarting the device...");
            shortEvent("RESTARTING", false);
            rtos::ThisThread::sleep_for(500ms);   // let the notifications go out
            NVIC_SystemReset();
            break;
        case 'F':
            g_printFeatures = !g_printFeatures;
            console(g_printFeatures ? "Feature log on" : "Feature log off");
            break;
        case 'R':
            g_streamRaw = !g_streamRaw;
            console(g_streamRaw ? "i,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,gyro" : "Raw stream off");
            break;
        case 'D': {
            // Dump the data saved at the last alert (or the current window) as CSV.
            dataMutex.lock();
            const bool haveSnap = snapshotCount > 0;
            if (!haveSnap) {
                snapshotCount = ring.size();
                ring.copyLast(snapshot, snapshotCount);
            }
            const uint32_t count = snapshotCount;
            dataMutex.unlock();
            if (Serial) {
                Serial.print(haveSnap ? "# snapshot of event #" : "# current window, no event yet");
                if (haveSnap) Serial.print(snapshotEvent);
                Serial.println();
                Serial.println("i,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,gyro");
                for (uint32_t i = 0; i < count; i++) {
                    const RawSample& s = snapshot[i];
                    snprintf(buf, sizeof buf, "%lu,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%u", (unsigned long)i,
                             s.a[0] * kAccLsbToG, s.a[1] * kAccLsbToG, s.a[2] * kAccLsbToG, s.g[0] * kGyroLsbToDps,
                             s.g[1] * kGyroLsbToDps, s.g[2] * kGyroLsbToDps, s.gyroValid);
                    Serial.println(buf);
                }
            }
            if (!haveSnap) snapshotCount = 0;
            ble.sendText(haveSnap ? "Event data dumped on USB serial." : "No event data yet (current window dumped).");
            break;
        }
        default:
            printHelp();
    }
}

static void printRaw(uint32_t start, uint32_t count) {
    if (!Serial) return;
    char buf[96];
    for (uint32_t i = 0; i < count; i++) {
        dataMutex.lock();
        const uint32_t back = ring.total() - (start + i);
        if (back == 0 || back > RING_SAMPLES) {
            dataMutex.unlock();
            continue;
        }
        const RawSample s = ring.recent(back, 0);
        dataMutex.unlock();
        snprintf(buf, sizeof buf, "%lu,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%u", (unsigned long)(start + i), s.a[0] * kAccLsbToG,
                 s.a[1] * kAccLsbToG, s.a[2] * kAccLsbToG, s.g[0] * kGyroLsbToDps, s.g[1] * kGyroLsbToDps,
                 s.g[2] * kGyroLsbToDps, s.gyroValid);
        Serial.println(buf);
    }
}

static void printFeatures(const OutMsg& m) {
    char buf[200];
    const WindowFeatures& f = m.f;
    snprintf(buf, sizeof buf,
             "t=%lu rms=%.2fg p2p=%.2f pk=%.2f gyro=%.0fdps%s f=%.2fHz band=%.2f per=%.2f trem=%.2f sat=%.2f %s "
             "score=%.0f | %s E=%.1f",
             (unsigned long)m.tS, f.accRms, f.accP2P, f.accPeak, f.gyroRms, f.gyroValid ? "" : "(off)", f.domFreq,
             f.bandRatio, f.periodicity, f.tremorRatio, f.satFrac, activityName(f.activity), f.score,
             stateName(detector.state()), detector.evidence());
    console(buf);
}

// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    leds.play(LedPattern::Boot);
    batteryInit();
    battery = batteryRead();

    if (!ble.begin()) handleFault(FAULT_BLE);
    ble.setBattery(battery.percent);

    button.fall(onButton);
    sensorThread.start(sensorTask);
    leds.setIdle(LedPattern::Idle);
    leds.play(LedPattern::Idle);
}

void loop() {
    static char serialLine[48];
    static int serialLen = 0;
    static uint32_t lastStatusMs = 0, lastLiveMs = 0, lastBatteryMs = 0, lastButtonMs = 0;
    static bool wasConnected = false;
    static bool greeted = false;

    // Block on the mailbox for up to 50 ms: the CPU sleeps while nothing happens.
    OutMsg* m = outbox.try_get_for(50ms);
    while (m) {
        switch (m->kind) {
            case MSG_EVENT: handleEvent(*m); break;
            case MSG_FAULT: handleFault(m->fault); break;
            case MSG_FEATURES: printFeatures(*m); break;
            case MSG_RAW: printRaw(m->rawStart, m->rawCount); break;
        }
        outbox.free(m);
        m = outbox.try_get();
    }

    ble.poll();
    const uint32_t now = nowMs();

    // Connection changes
    if (ble.connected() != wasConnected) {
        wasConnected = ble.connected();
        const LedPattern idle = wasConnected ? LedPattern::IdleConnected : LedPattern::Idle;
        leds.setIdle(idle);
        if (leds.current() == LedPattern::Idle || leds.current() == LedPattern::IdleConnected) leds.play(idle);
        if (wasConnected) {
            lastStatusMs = 0;   // send a status soon after connecting
            console("Phone connected");
        } else {
            console("Phone disconnected");
        }
    }

    // Wearer button
    if (flags.get() & FLAG_BUTTON) {
        flags.clear(FLAG_BUTTON);
        if (now - lastButtonMs > 500) {   // debounce
            lastButtonMs = now;
            wearerInput("button");
        }
    }

    // Commands from the phone
    char cmd[41];
    if (ble.takeCommand(cmd, sizeof cmd)) handleCommand(cmd, "phone");

    // Commands from the USB serial console
    while (Serial && Serial.available()) {
        const char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            serialLine[serialLen] = 0;
            if (serialLen > 0) handleCommand(serialLine, "serial");
            serialLen = 0;
        } else if (serialLen < (int)sizeof(serialLine) - 1) {
            serialLine[serialLen++] = c;
        }
    }
    if (Serial && !greeted) {
        greeted = true;
        console("SynapSense " FW_VERSION " - educational prototype, not a medical device.");
        printHelp();
    }

    // Battery (every minute)
    if (lastBatteryMs == 0 || now - lastBatteryMs > BATTERY_PERIOD_S * 1000u) {
        lastBatteryMs = now;
        battery = batteryRead();
        ble.setBattery(battery.percent);
        if (battery.present && !battery.charging) {
            if (!lowBattery && battery.volts < LOW_BATT_V) {
                lowBattery = true;
                handleFault(FAULT_LOW_BATTERY);
            } else if (lowBattery && battery.volts > LOW_BATT_CLEAR_V) {
                lowBattery = false;
                handleFault(INFO_BATTERY_OK);
            }
        }
    }

    // Status (every 30 s while connected)
    if (ble.connected() && (lastStatusMs == 0 || now - lastStatusMs > STATUS_PERIOD_S * 1000u)) {
        lastStatusMs = now;
        char buf[120];
        statusText(buf, sizeof buf);
        ble.sendText(buf);
    }

    // Live status characteristic (every second while connected)
    if (ble.connected() && now - lastLiveMs >= LIVE_STATUS_MS) {
        lastLiveMs = now;
        char buf[40];
        liveStatus(buf, sizeof buf);
        ble.setStatus(buf);
    }
}
