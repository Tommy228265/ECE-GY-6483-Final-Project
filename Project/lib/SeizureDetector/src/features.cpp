#include "features.h"

#include <math.h>

#include "fft.h"

namespace synapsense {

const char* activityName(Activity a) {
    switch (a) {
        case Activity::Still: return "still";
        case Activity::Light: return "light";
        case Activity::Locomotion: return "walk/run";
        case Activity::Vigorous: return "vigorous";
    }
    return "?";
}

namespace {

// Working buffers (static so they do not live on the small RTOS thread stack;
// computeFeatures is only called from one thread).
float s_dyn[3][kWindow];
float s_re[kWindow];
float s_im[kWindow];
float s_psd[kWindow / 2 + 1];
float s_hann[kWindow];
bool s_hannReady = false;

inline float clamp01(float v) { return v < 0.f ? 0.f : (v > 1.f ? 1.f : v); }

// Linear ramp: 0 at lo, 1 at hi.
inline float ramp(float v, float lo, float hi) { return clamp01((v - lo) / (hi - lo)); }

// Remove the mean of x[0..n) into out; return the variance.
float detrend(const float* x, float* out, size_t n) {
    float m = 0.f;
    for (size_t i = 0; i < n; i++) m += x[i];
    m /= (float)n;
    float v = 0.f;
    for (size_t i = 0; i < n; i++) {
        out[i] = x[i] - m;
        v += out[i] * out[i];
    }
    return v / (float)n;
}

inline size_t hzToBin(float hz) { return (size_t)(hz * kWindow / kFs + 0.5f); }

}  // namespace

WindowFeatures computeFeatures(const float* ax, const float* ay, const float* az,
                               const float* gx, const float* gy, const float* gz,
                               bool gyroValid) {
    const size_t n = kWindow;
    WindowFeatures f = {};
    f.gyroValid = gyroValid;

    if (!s_hannReady) {
        for (size_t i = 0; i < n; i++) s_hann[i] = 0.5f - 0.5f * cosf(2.f * (float)M_PI * i / n);
        s_hannReady = true;
    }

    // --- Intensity features -------------------------------------------------
    const float* acc[3] = {ax, ay, az};
    float varSum = 0.f;
    for (int a = 0; a < 3; a++) varSum += detrend(acc[a], s_dyn[a], n);
    f.accRms = sqrtf(varSum);

    float magMin = 1e9f, magMax = 0.f, prevMag = 0.f, jerk2 = 0.f;
    size_t sat = 0;
    for (size_t i = 0; i < n; i++) {
        const float mag = sqrtf(ax[i] * ax[i] + ay[i] * ay[i] + az[i] * az[i]);
        if (mag < magMin) magMin = mag;
        if (mag > magMax) magMax = mag;
        if (i > 0) {
            const float j = (mag - prevMag) * kFs;
            jerk2 += j * j;
        }
        prevMag = mag;
        const float lim = 0.98f * kAccFullScale;
        bool clip = fabsf(ax[i]) > lim || fabsf(ay[i]) > lim || fabsf(az[i]) > lim;
        if (gyroValid) {
            const float glim = 0.98f * kGyroFullScale;
            clip = clip || fabsf(gx[i]) > glim || fabsf(gy[i]) > glim || fabsf(gz[i]) > glim;
        }
        if (clip) sat++;
    }
    f.accP2P = magMax - magMin;
    f.accPeak = magMax;
    f.jerkRms = sqrtf(jerk2 / (float)(n - 1));
    f.satFrac = (float)sat / (float)n;

    if (gyroValid) {
        // Detrending removes gyro bias, so no separate bias calibration is needed.
        const float* gyr[3] = {gx, gy, gz};
        float gv = 0.f;
        for (int a = 0; a < 3; a++) {
            float m = 0.f;
            for (size_t i = 0; i < n; i++) m += gyr[a][i];
            m /= (float)n;
            for (size_t i = 0; i < n; i++) {
                const float d = gyr[a][i] - m;
                gv += d * d;
            }
        }
        f.gyroRms = sqrtf(gv / (float)n);
    }

    // --- Spectrum: sum of the power spectra of the three dynamic axes -------
    for (size_t k = 0; k <= n / 2; k++) s_psd[k] = 0.f;
    for (int a = 0; a < 3; a++) {
        for (size_t i = 0; i < n; i++) {
            s_re[i] = s_dyn[a][i] * s_hann[i];
            s_im[i] = 0.f;
        }
        fft(s_re, s_im, n);
        for (size_t k = 0; k <= n / 2; k++) s_psd[k] += s_re[k] * s_re[k] + s_im[k] * s_im[k];
    }
    const size_t kLo = hzToBin(0.5f), kHi = hzToBin(20.0f);
    const size_t kClLo = hzToBin(1.8f), kClHi = hzToBin(9.0f);
    const size_t kTrLo = hzToBin(8.0f);
    float total = 0.f, clonic = 0.f, tremor = 0.f, best = -1.f;
    size_t kBest = kLo;
    for (size_t k = kLo; k <= kHi; k++) {
        total += s_psd[k];
        if (k >= kClLo && k <= kClHi) clonic += s_psd[k];
        if (k >= kTrLo) tremor += s_psd[k];
        if (s_psd[k] > best) { best = s_psd[k]; kBest = k; }
    }
    // Parabolic interpolation of the peak for sub-bin frequency accuracy
    float delta = 0.f;
    if (kBest > kLo && kBest < kHi) {
        const float a = s_psd[kBest - 1], b = s_psd[kBest], c = s_psd[kBest + 1];
        const float den = a - 2.f * b + c;
        if (fabsf(den) > 1e-12f) delta = 0.5f * (a - c) / den;
    }
    f.domFreq = ((float)kBest + delta) * kFs / (float)n;
    f.bandRatio = total > 0.f ? clonic / total : 0.f;
    f.tremorRatio = total > 0.f ? tremor / total : 0.f;

    // --- Periodicity: normalized autocorrelation over periods 1.5-10 Hz ----
    const int lagMin = (int)(kFs / 10.0f);        // 5 samples  (10 Hz)
    const int lagMax = (int)(kFs / 1.5f + 0.5f);  // 35 samples (1.5 Hz)
    float bestR = 0.f;
    bool passedZero = false;
    for (int lag = 1; lag <= lagMax; lag++) {
        float num = 0.f, e0 = 0.f, e1 = 0.f;
        for (int a = 0; a < 3; a++) {
            const float* d = s_dyn[a];
            for (size_t i = 0; i + lag < n; i++) {
                num += d[i] * d[i + lag];
                e0 += d[i] * d[i];
                e1 += d[i + lag] * d[i + lag];
            }
        }
        const float r = (e0 > 0.f && e1 > 0.f) ? num / sqrtf(e0 * e1) : 0.f;
        // Only count peaks after the autocorrelation first drops below zero,
        // so a slowly varying signal (high r at small lags) is not "periodic".
        if (r < 0.f) passedZero = true;
        if (passedZero && lag >= lagMin && r > bestR) bestR = r;
    }
    f.periodicity = bestR;

    // --- Activity context ----------------------------------------------------
    if (f.accRms < 0.03f) {
        f.activity = Activity::Still;
    } else if (f.domFreq >= 0.6f && f.domFreq <= 2.4f && f.accRms >= 0.08f && f.bandRatio < 0.5f) {
        f.activity = Activity::Locomotion;
    } else if (f.accRms < 0.25f) {
        f.activity = Activity::Light;
    } else {
        f.activity = Activity::Vigorous;
    }

    // --- Clonic-movement likeness score (0-100) -----------------------------
    // Each term is 0..1; weights sum to 1.
    const float sEnergy = ramp(f.accRms, 0.20f, 1.00f);
    float sFreq;
    if (f.domFreq < 1.8f) sFreq = ramp(f.domFreq, 1.2f, 1.8f);
    else if (f.domFreq <= 7.5f) sFreq = 1.f;
    else sFreq = 1.f - ramp(f.domFreq, 7.5f, 9.5f);
    const float sBand = ramp(f.bandRatio, 0.35f, 0.75f);
    const float sPeriod = ramp(f.periodicity, 0.20f, 0.60f);
    // Without gyro data the rotation term is neutral.
    const float sGyro = gyroValid ? ramp(f.gyroRms, 50.f, 300.f) : 0.5f;
    f.score = 100.f * (0.35f * sEnergy + 0.20f * sFreq + 0.10f * sBand +
                       0.20f * sPeriod + 0.15f * sGyro);
    return f;
}

}  // namespace synapsense
