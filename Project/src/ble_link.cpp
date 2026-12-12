#include "ble_link.h"

#include <ArduinoBLE.h>
#include <string.h>

#include "config.h"
#include "utility/ATT.h"

BleLink ble;

namespace {
BLEService nusService(UUID_NUS_SERVICE);
constexpr int kTxMax = 120;
BLECharacteristic nusTx(UUID_NUS_TX, BLERead | BLENotify, kTxMax);
BLECharacteristic nusRx(UUID_NUS_RX, BLEWrite | BLEWriteWithoutResponse, 40);

BLEService ssService(UUID_SS_SERVICE);
constexpr int kShortMax = 40;
BLECharacteristic eventChar(UUID_SS_EVENT, BLERead | BLENotify, kShortMax);
BLECharacteristic statusChar(UUID_SS_STATUS, BLERead | BLENotify, kShortMax);
BLECharacteristic cmdChar(UUID_SS_COMMAND, BLEWrite | BLEWriteWithoutResponse, 40);
BLECharacteristic recordChar(UUID_SS_RECORD, BLERead | BLENotify, sizeof(AlertRecord), true);

BLEService batteryService("180F");
BLEUnsignedCharCharacteristic batteryLevel("2A19", BLERead | BLENotify);

volatile bool g_connected = false;
char g_cmd[41];
volatile bool g_cmdReady = false;

void onConnect(BLEDevice) { g_connected = true; }
void onDisconnect(BLEDevice) { g_connected = false; }

void onRxWritten(BLEDevice, BLECharacteristic c) {
    int n = c.valueLength();
    if (n > 40) n = 40;
    memcpy(g_cmd, c.value(), n);
    g_cmd[n] = 0;
    g_cmdReady = true;
}

// Payload size usable in one notification for the current central.
int notifyPayload() {
    for (uint16_t h = 0; h < 8; h++)
        if (ATT.connected(h)) {
            const int n = ATT.mtu(h) - 3;
            return n < kTxMax ? n : kTxMax;
        }
    return 20;
}
}  // namespace

bool BleLink::begin() {
    if (!BLE.begin()) return false;
    BLE.setLocalName(BLE_NAME);
    BLE.setDeviceName(BLE_NAME);
    BLE.setAdvertisingInterval(BLE_ADV_INTERVAL);
    BLE.setConnectionInterval(BLE_CONN_MIN, BLE_CONN_MAX);

    // SynapSense service first, so it is at the top of the list in nRF Connect.
    ssService.addCharacteristic(eventChar);
    ssService.addCharacteristic(statusChar);
    ssService.addCharacteristic(cmdChar);
    ssService.addCharacteristic(recordChar);
    BLE.addService(ssService);

    nusService.addCharacteristic(nusTx);
    nusService.addCharacteristic(nusRx);
    BLE.addService(nusService);

    batteryService.addCharacteristic(batteryLevel);
    BLE.addService(batteryService);

    BLE.setAdvertisedService(ssService);
    BLE.setEventHandler(BLEConnected, onConnect);
    BLE.setEventHandler(BLEDisconnected, onDisconnect);
    nusRx.setEventHandler(BLEWritten, onRxWritten);
    cmdChar.setEventHandler(BLEWritten, onRxWritten);

    nusTx.writeValue("SynapSense ready");
    eventChar.writeValue("READY");
    statusChar.writeValue("STARTING");
    batteryLevel.writeValue((uint8_t)0);
    BLE.advertise();
    return true;
}

void BleLink::poll() {
    BLE.poll();
    connected_ = g_connected;
}

void BleLink::sendText(const char* text) {
    if (!connected_) {
        nusTx.writeValue(text);   // keep the last message readable
        return;
    }
    const int max = notifyPayload();
    int len = strlen(text);
    const char* p = text;
    while (len > 0) {
        int n = len > max ? max : len;
        if (n < len) {
            // break at a space so words are not split between notifications
            for (int k = n; k > max / 2; k--)
                if (p[k] == ' ') { n = k + 1; break; }
        }
        nusTx.writeValue((const uint8_t*)p, n);
        p += n;
        len -= n;
        if (len > 0) {
            // give the radio a connection event to send this chunk
            rtos::ThisThread::sleep_for(std::chrono::milliseconds(30));
            BLE.poll();
        }
    }
}

void BleLink::sendEvent(const char* text) { eventChar.writeValue(text); }

void BleLink::sendAlert(const AlertRecord& r) { recordChar.writeValue((const uint8_t*)&r, sizeof(r)); }

void BleLink::setStatus(const char* text) {
    // notify only when the text changes
    const int n = strlen(text);
    if (n == statusChar.valueLength() && memcmp(statusChar.value(), text, n) == 0) return;
    statusChar.writeValue(text);
}

void BleLink::setBattery(uint8_t percent) {
    if (batteryLevel.value() != percent) batteryLevel.writeValue(percent);
}

bool BleLink::takeCommand(char* out, int max) {
    if (!g_cmdReady) return false;
    strncpy(out, g_cmd, max - 1);
    out[max - 1] = 0;
    g_cmdReady = false;
    return true;
}
