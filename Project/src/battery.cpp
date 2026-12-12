#include "battery.h"

#include <Arduino.h>

#include "config.h"

namespace {
mbed::DigitalOut vbatEnable(PIN_VBAT_EN, 0);   // keep LOW: enables the divider and protects P0.31
mbed::DigitalIn chargingPin(PIN_CHARGING, PullUp);

// Typical single-cell LiPo open-circuit curve (V -> %)
const float kCurveV[] = {3.30f, 3.50f, 3.60f, 3.70f, 3.75f, 3.80f, 3.85f, 3.95f, 4.05f, 4.15f, 4.20f};
const float kCurveP[] = {0.f, 5.f, 10.f, 20.f, 30.f, 40.f, 50.f, 65.f, 80.f, 95.f, 100.f};
}  // namespace

void batteryInit() {
    analogReference(AR_INTERNAL2V4);   // 0.6 V internal reference, gain 1/4 -> 2.4 V full scale
    analogReadResolution(12);
}

BatteryStatus batteryRead() {
    uint32_t acc = 0;
    for (int i = 0; i < 8; i++) acc += analogRead(PIN_VBAT);   // analog input 6 = P0.31 = VBAT sense
    const float vPin = (acc / 8.f) / 4095.f * 2.4f;
    BatteryStatus s;
    s.volts = vPin * (1000.f + 510.f) / 510.f;          // 1 M / 510 k divider
    s.charging = chargingPin.read() == 0;
    s.present = s.volts > 3.0f && s.volts < 4.4f;
    float p = 0.f;
    if (s.volts >= kCurveV[10]) {
        p = 100.f;
    } else {
        for (int i = 1; i < 11; i++) {
            if (s.volts < kCurveV[i]) {
                const float u = (s.volts - kCurveV[i - 1]) / (kCurveV[i] - kCurveV[i - 1]);
                p = kCurveP[i - 1] + (u < 0.f ? 0.f : u) * (kCurveP[i] - kCurveP[i - 1]);
                break;
            }
        }
    }
    s.percent = (uint8_t)(p + 0.5f);
    return s;
}
