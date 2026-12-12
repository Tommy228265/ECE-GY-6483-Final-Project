// LiPo battery voltage / state-of-charge (XIAO on-board divider on P0.31).
#pragma once

#include <stdint.h>

struct BatteryStatus {
    float volts;
    uint8_t percent;
    bool charging;
    bool present;    // a plausible LiPo voltage was measured
};

void batteryInit();
BatteryStatus batteryRead();
