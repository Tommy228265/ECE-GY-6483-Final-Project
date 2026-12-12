#include "imu.h"

#include "config.h"

using namespace std::chrono_literals;

namespace {
// LSM6DS3TR-C registers
constexpr uint8_t FIFO_CTRL1 = 0x06;   // FTH[7:0] (watermark, in 16-bit words)
constexpr uint8_t FIFO_CTRL2 = 0x07;   // FTH[10:8]
constexpr uint8_t FIFO_CTRL3 = 0x08;   // DEC_FIFO_GYRO[5:3], DEC_FIFO_XL[2:0]
constexpr uint8_t FIFO_CTRL4 = 0x09;
constexpr uint8_t FIFO_CTRL5 = 0x0A;   // ODR_FIFO[6:3], FIFO_MODE[2:0]
constexpr uint8_t INT1_CTRL = 0x0D;
constexpr uint8_t WHO_AM_I = 0x0F;     // 0x6A
constexpr uint8_t CTRL1_XL = 0x10;
constexpr uint8_t CTRL2_G = 0x11;
constexpr uint8_t CTRL3_C = 0x12;
constexpr uint8_t CTRL6_C = 0x15;
constexpr uint8_t CTRL7_G = 0x16;
constexpr uint8_t FIFO_STATUS1 = 0x3A;
constexpr uint8_t FIFO_DATA_OUT_L = 0x3E;

constexpr uint8_t ODR_52HZ = 0x3 << 4;
constexpr uint8_t XL_FS_8G = 0x3 << 2;
constexpr uint8_t G_FS_2000 = 0x3 << 2;
constexpr uint8_t FIFO_ODR_52HZ = 0x3 << 3;
constexpr uint8_t FIFO_BYPASS = 0x0;
constexpr uint8_t FIFO_CONTINUOUS = 0x6;

constexpr int kSetsPerIrq = 52;        // watermark: one interrupt per second
constexpr int kMaxChunkSets = 16;      // sample sets per I2C burst
}  // namespace

Imu::Imu(PinName sda, PinName scl, PinName power) : power_(power, 0), sda_(sda), scl_(scl) {}

bool Imu::writeReg(uint8_t reg, uint8_t val) {
    const char buf[2] = {(char)reg, (char)val};
    if (i2c_->write(IMU_I2C_ADDR, buf, 2) != 0) {
        i2cErrors_++;
        return false;
    }
    return true;
}

bool Imu::readRegs(uint8_t reg, uint8_t* buf, int len) {
    const char r = (char)reg;
    if (i2c_->write(IMU_I2C_ADDR, &r, 1, true) != 0 || i2c_->read(IMU_I2C_ADDR, (char*)buf, len) != 0) {
        i2cErrors_++;
        return false;
    }
    return true;
}

uint8_t Imu::whoAmI() {
    uint8_t v = 0;
    readRegs(WHO_AM_I, &v, 1);
    return v;
}

bool Imu::begin() {
    // The IMU is powered from a GPIO: use the high-drive output mode (H0H1),
    // as the standard drive cannot supply the sensor's start-up current.
    NRF_P1->PIN_CNF[8] = (NRF_P1->PIN_CNF[8] & ~GPIO_PIN_CNF_DRIVE_Msk) |
                         (GPIO_PIN_CNF_DRIVE_H0H1 << GPIO_PIN_CNF_DRIVE_Pos);
    power_ = 1;
    rtos::ThisThread::sleep_for(50ms);   // IMU boot time
    if (!i2c_) i2c_ = new mbed::I2C(sda_, scl_);
    i2c_->frequency(IMU_I2C_HZ);
    lastWho_ = whoAmI();
    if (lastWho_ != 0x6A) return false;

    bool ok = writeReg(CTRL3_C, 0x01);   // software reset
    rtos::ThisThread::sleep_for(10ms);
    ok &= writeReg(CTRL3_C, 0x44);       // BDU = 1, IF_INC = 1 (auto-increment)
    ok &= writeReg(CTRL1_XL, ODR_52HZ | XL_FS_8G);
    ok &= writeReg(CTRL6_C, 0x10);       // XL_HM_MODE = 1: accelerometer low-power/normal mode
    ok &= writeReg(CTRL7_G, 0x80);       // G_HM_MODE = 1: gyroscope normal (low-power) mode
    ok &= writeReg(INT1_CTRL, 0x08);     // INT1 <- FIFO threshold (watermark)
    gyroOn_ = false;
    ok &= configureFifo();
    return ok;
}

void Imu::powerDown() { power_ = 0; }

// Gyro on: FIFO pattern = Gx Gy Gz XLx XLy XLz (6 words per set). Gyro off: XL only.
bool Imu::configureFifo() {
    const int words = kSetsPerIrq * (gyroOn_ ? 6 : 3);
    bool ok = writeReg(FIFO_CTRL5, FIFO_ODR_52HZ | FIFO_BYPASS);   // bypass empties the FIFO
    ok &= writeReg(CTRL2_G, gyroOn_ ? (ODR_52HZ | G_FS_2000) : 0x00);
    ok &= writeReg(FIFO_CTRL1, words & 0xFF);
    ok &= writeReg(FIFO_CTRL2, (words >> 8) & 0x07);
    ok &= writeReg(FIFO_CTRL3, gyroOn_ ? 0x09 : 0x01);             // no decimation
    ok &= writeReg(FIFO_CTRL4, 0x00);
    ok &= writeReg(FIFO_CTRL5, FIFO_ODR_52HZ | FIFO_CONTINUOUS);
    return ok;
}

bool Imu::setGyro(bool on) {
    if (on == gyroOn_) return true;
    gyroOn_ = on;
    settle_ = on ? GYRO_SETTLE_SAMPLES : 0;
    return configureFifo();
}

int Imu::readFifo(RawSample* out, int max, bool* overrun) {
    uint8_t st[4];
    if (!readRegs(FIFO_STATUS1, st, 4)) return -1;
    int words = st[0] | ((st[1] & 0x07) << 8);
    if (overrun) *overrun = (st[1] & 0x40) != 0;
    const int perSet = gyroOn_ ? 6 : 3;
    int pattern = st[2] | ((st[3] & 0x03) << 8);   // index of the next word to be read

    // Re-align to the start of a sample set if needed (e.g. after an overrun).
    uint8_t tmp[kMaxChunkSets * 12];
    if (pattern % perSet != 0) {
        const int skip = perSet - (pattern % perSet);
        if (words < skip) return 0;
        for (int i = 0; i < skip; i++)
            if (!readRegs(FIFO_DATA_OUT_L, tmp, 2)) return -1;
        words -= skip;
    }

    int sets = words / perSet;
    if (sets > max) sets = max;
    int n = 0;
    while (n < sets) {
        int chunk = sets - n;
        if (chunk > kMaxChunkSets) chunk = kMaxChunkSets;
        // FIFO_DATA_OUT_L/H: with IF_INC the address wraps from 0x3F back to 0x3E,
        // so many words can be read in one burst.
        if (!readRegs(FIFO_DATA_OUT_L, tmp, chunk * perSet * 2)) return -1;
        for (int s = 0; s < chunk; s++) {
            const uint8_t* p = tmp + s * perSet * 2;
            RawSample& r = out[n + s];
            if (gyroOn_) {
                for (int k = 0; k < 3; k++) r.g[k] = (int16_t)(p[2 * k] | (p[2 * k + 1] << 8));
                p += 6;
                r.gyroValid = settle_ > 0 ? 0 : 1;
                if (settle_ > 0) settle_--;
            } else {
                r.g[0] = r.g[1] = r.g[2] = 0;
                r.gyroValid = 0;
            }
            for (int k = 0; k < 3; k++) r.a[k] = (int16_t)(p[2 * k] | (p[2 * k + 1] << 8));
        }
        n += chunk;
    }
    return n;
}
