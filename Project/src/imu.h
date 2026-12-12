// Register-level driver for the on-board LSM6DS3TR-C 6-axis IMU.
//
// Power-saving design:
//  * accelerometer + gyroscope at 52 Hz in low-power / normal mode
//  * samples are batched in the IMU's 4 kB hardware FIFO; the FIFO watermark
//    raises INT1 once per second, so the MCU sleeps between batches instead
//    of waking 52 times per second
//  * the gyroscope can be powered down while the wrist is still
#pragma once

#include <stdint.h>

#include "mbed.h"

struct RawSample {
    int16_t a[3];     // accelerometer, 0.244 mg/LSB (+/-8 g)
    int16_t g[3];     // gyroscope, 70 mdps/LSB (+/-2000 dps); 0 when gyro is off
    uint8_t gyroValid;
};

constexpr float kAccLsbToG = 0.000244f;
constexpr float kGyroLsbToDps = 0.070f;

class Imu {
public:
    Imu(PinName sda, PinName scl, PinName power);
    uint8_t lastWhoAmI() const { return lastWho_; }

    bool begin();                 // power up, verify WHO_AM_I, configure FIFO
    void powerDown();
    bool setGyro(bool on);        // reconfigures the FIFO pattern
    bool gyroOn() const { return gyroOn_; }

    // Read every complete sample set currently in the FIFO (up to max).
    // Returns the number of samples, or -1 on an I2C error.
    int readFifo(RawSample* out, int max, bool* overrun);

    uint8_t whoAmI();
    uint32_t i2cErrors() const { return i2cErrors_; }

private:
    bool writeReg(uint8_t reg, uint8_t val);
    bool readRegs(uint8_t reg, uint8_t* buf, int len);
    bool configureFifo();

    mbed::DigitalOut power_;
    PinName sda_, scl_;
    mbed::I2C* i2c_ = nullptr;     // created after the sensor is powered
    uint8_t lastWho_ = 0;
    bool gyroOn_ = false;
    int settle_ = 0;             // gyro samples still to be marked invalid after power-up
    uint32_t i2cErrors_ = 0;
};
