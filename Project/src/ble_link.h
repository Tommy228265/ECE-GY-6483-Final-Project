// Bluetooth Low Energy link to the phone (ArduinoBLE on the Mbed Cordio stack).
//
// Services
//  * SynapSense service          - Event  : short event text, e.g. "SEIZURE ENDED, lasted 33s"
//                                 Status : live status text, e.g. "IDLE 12mg 0.0Hz 91%" (1/s)
//                                 Command: text commands (C = cancel, ...)
//                                 Record : 20-byte binary event record (notify)
//  * Nordic UART Service (NUS)  - TX notify: detailed messages and instructions
//                                 RX write : text commands
//  * Battery Service (0x180F)    - Battery Level (0x2A19, read/notify)
//
// All functions must be called from the main thread only.
#pragma once

#include <stdint.h>

#include "detector.h"

// Binary alert record (little endian, 20 bytes, fits the default 23-byte MTU)
struct __attribute__((packed)) AlertRecord {
    uint8_t type;        // synapsense::DetEventType, or 0x80 + fault code
    uint8_t state;       // synapsense::DetState
    uint16_t eventId;
    uint32_t uptimeS;
    uint32_t onsetS;
    uint16_t durationS;
    uint8_t confidence;  // %
    uint8_t freqX10;     // dominant frequency x 10 (Hz)
    uint16_t accRmsMg;   // mean dynamic acceleration RMS (mg)
    uint8_t battery;     // %
    uint8_t flags;       // bit0 tonic phase seen, bit1 low quality, bit2 test/demo
};
static_assert(sizeof(AlertRecord) == 20, "AlertRecord must be 20 bytes");

class BleLink {
public:
    bool begin();
    void poll();
    bool connected() const { return connected_; }

    // Send a text line on NUS TX (split to fit the negotiated MTU).
    void sendText(const char* text);
    void sendEvent(const char* text);     // short text on the Event characteristic
    void sendAlert(const AlertRecord& r);
    void setStatus(const char* text);     // live status characteristic (notifies on change)
    void setBattery(uint8_t percent);

    // Returns true and copies the command if the phone wrote one.
    bool takeCommand(char* out, int max);

private:
    bool connected_ = false;
};

extern BleLink ble;
