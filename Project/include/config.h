// SynapSense firmware configuration: pins, timing, BLE identifiers.
#pragma once

#include "mbed.h"

// ---- XIAO nRF52840 Sense pins (from the board variant) ---------------------
// On-board LSM6DS3TR-C IMU (internal I2C bus, separate from the D4/D5 header pins)
#define PIN_IMU_SDA     P0_7
#define PIN_IMU_SCL     P0_27
#define PIN_IMU_POWER   P1_8     // IMU supply is switched by a GPIO
#define PIN_IMU_INT1    P0_11    // IMU interrupt 1 -> FIFO watermark
// RGB LED (active low)
#define PIN_LED_RED     P0_26
#define PIN_LED_GREEN   P0_30
#define PIN_LED_BLUE    P0_6
// Battery monitor: VBAT -> 1M/510k divider -> P0.31 (A6). P0.14 low enables the divider.
#define PIN_VBAT_ADC    P0_31
#define PIN_VBAT_EN     P0_14
#define PIN_CHARGING    P0_17    // ~CHG: low while the battery is charging
// Microphone power (not used: kept off to save power)
#define PIN_MIC_POWER   P1_10
// Optional wearer button between D1 and GND (cancel / acknowledge)
#define PIN_BUTTON      P0_3

// ---- IMU / processing --------------------------------------------------------
#define IMU_I2C_ADDR        (0x6A << 1)
#define IMU_I2C_HZ          400000
#define RING_SAMPLES        1024     // 19.7 s of raw 6-axis data at 52 Hz (power of two)
#define FIFO_TIMEOUT_MS     1500     // missing watermark interrupt -> poll the FIFO anyway
#define GYRO_IDLE_OFF_S     20       // gyro powered down after this long without movement
#define GYRO_SETTLE_SAMPLES 26       // gyro samples discarded after power-up (0.5 s)
#define MOTION_ON_G         0.05f    // movement that wakes the gyro (g, RMS of |a| change)

// ---- Status / power ----------------------------------------------------------
#define STATUS_PERIOD_S     30       // full status line on the UART service while connected
#define LIVE_STATUS_MS      1000     // live status characteristic update period
#define BATTERY_PERIOD_S    60
#define LOW_BATT_V          3.50f
#define LOW_BATT_CLEAR_V    3.65f
#define NOT_WORN_S          1800     // perfectly still this long -> "device may not be worn"
#define NOT_WORN_RMS_G      0.006f

// ---- BLE ---------------------------------------------------------------------
#define BLE_NAME            "SynapSense"
#define BLE_ADV_INTERVAL    800      // x0.625 ms = 500 ms
#define BLE_CONN_MIN        80       // x1.25 ms = 100 ms
#define BLE_CONN_MAX        160      // x1.25 ms = 200 ms
// Nordic UART Service (text messages / commands; works with nRF Connect, nRF Toolbox UART,
// Bluefruit Connect, Serial Bluetooth Terminal, ...)
#define UUID_NUS_SERVICE    "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define UUID_NUS_RX         "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // phone -> device (write)
#define UUID_NUS_TX         "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // device -> phone (notify)
// SynapSense service (compact binary alert record + status text)
#define UUID_SS_SERVICE     "7B3A0001-3C2D-4F8E-9A61-5E2B7C9D1A00"
#define UUID_SS_EVENT       "7B3A0002-3C2D-4F8E-9A61-5E2B7C9D1A00"   // short event text (notify)
#define UUID_SS_STATUS      "7B3A0003-3C2D-4F8E-9A61-5E2B7C9D1A00"   // live status text, 1/s (notify)
#define UUID_SS_COMMAND     "7B3A0004-3C2D-4F8E-9A61-5E2B7C9D1A00"   // text commands (write)
#define UUID_SS_RECORD      "7B3A0005-3C2D-4F8E-9A61-5E2B7C9D1A00"   // 20-byte binary event record

#define FW_VERSION          "1.0.0"
