#include "fall.h"

#include <math.h>

namespace synapsense {

void FallDetector::reset() {
    st_ = St::Idle;
    count_ = 0;
}

void FallDetector::startImpact(float m) {
    st_ = St::Settle;
    peak_ = m;
    impactN_ = n_;
    timer_ = cfg_.settleSamples;
    waited_ = 0;
}

bool FallDetector::update(float ax, float ay, float az) {
    const float m = sqrtf(ax * ax + ay * ay + az * az);
    n_++;

    switch (st_) {
        case St::Idle:
            if (m < cfg_.freeFallG) {
                if (++count_ >= cfg_.freeFallMin) st_ = St::FreeFall;
            } else {
                count_ = 0;
                if (m >= cfg_.impactAloneG) {
                    freeFall_ = false;
                    startImpact(m);
                }
            }
            break;

        case St::FreeFall:
            if (m >= cfg_.freeFallG) {
                freeFall_ = true;
                if (m >= cfg_.impactAfterFreeFallG) {
                    startImpact(m);
                } else {
                    st_ = St::AwaitImpact;
                    timer_ = cfg_.impactWindow;
                }
            }
            break;

        case St::AwaitImpact:
            if (m >= cfg_.impactAfterFreeFallG) {
                startImpact(m);
            } else if (--timer_ == 0) {
                reset();
            }
            break;

        case St::Settle:
            if (m > peak_) peak_ = m;
            waited_++;
            if (--timer_ == 0) {
                if (cfg_.stillSamples == 0) {
                    reset();
                    return true;
                }
                st_ = St::Still;
                count_ = 0;
                lo_ = hi_ = m;
            }
            break;

        case St::Still:
            if (m < lo_) lo_ = m;
            if (m > hi_) hi_ = m;
            if (hi_ - lo_ > cfg_.stillRangeG) {
                count_ = 0;       // movement: restart the stillness interval here
                lo_ = hi_ = m;
            } else if (++count_ >= cfg_.stillSamples) {
                reset();
                return true;
            }
            if (++waited_ >= cfg_.maxWaitSamples) reset();
            break;
    }
    return false;
}

}  // namespace synapsense
