// Circular buffer of raw IMU samples (the real-time data window kept on the
// controller). Written by the sensor thread, read by the detector and by the
// event snapshot / dump code. Callers must hold the buffer mutex.
#pragma once

#include <stdint.h>

#include "imu.h"

template <uint32_t N>
class SampleRing {
    static_assert((N & (N - 1)) == 0, "N must be a power of two");

public:
    void push(const RawSample& s) {
        buf_[head_ & (N - 1)] = s;
        head_++;
    }
    uint32_t total() const { return head_; }     // samples written since start
    uint32_t size() const { return head_ < N ? head_ : N; }
    // i-th most recent sample counted from the oldest of the last `count` samples
    const RawSample& recent(uint32_t count, uint32_t i) const {
        return buf_[(head_ - count + i) & (N - 1)];
    }
    // Copy the last `count` samples (oldest first) to out.
    void copyLast(RawSample* out, uint32_t count) const {
        for (uint32_t i = 0; i < count; i++) out[i] = recent(count, i);
    }

private:
    RawSample buf_[N];
    uint32_t head_ = 0;
};
