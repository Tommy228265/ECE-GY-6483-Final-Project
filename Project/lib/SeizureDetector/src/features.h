// Feature extraction for one analysis window of IMU data.
// Portable C++ (no Arduino / mbed), unit-tested on the host.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace synapsense {

constexpr float kFs = 52.0f;          // IMU output data rate (Hz)
constexpr size_t kWindow = 256;       // analysis window: 256 samples = 4.92 s
constexpr size_t kHop = 52;           // new window every 52 samples = 1 s (80% overlap)

enum class Activity : uint8_t {
    Still = 0,       // essentially no movement
    Light,           // ordinary low-intensity movement
    Locomotion,      // walking / running: periodic arm swing at 0.6-2.4 Hz
    Vigorous,        // strong movement that is not locomotion
};

const char* activityName(Activity a);

struct WindowFeatures {
    // Movement intensity
    float accRms;        // RMS of dynamic acceleration vector (g), gravity/orientation removed
    float accP2P;        // peak-to-peak of |a| (g)
    float accPeak;       // max |a| in the window (g), used for impact detection
    float jerkRms;       // RMS of d|a|/dt (g/s)
    float gyroRms;       // RMS of detrended angular-rate vector (deg/s); 0 if gyro off
    bool gyroValid;      // gyro was powered for the whole window
    // Rhythm
    float domFreq;       // dominant frequency of dynamic acceleration, 0.5-20 Hz (Hz)
    float bandRatio;     // power in clonic band (1.8-9 Hz) / power in 0.5-20 Hz
    float periodicity;   // max normalized autocorrelation for periods 1.5-10 Hz (0..1)
    float tremorRatio;   // power in 8-20 Hz / power in 0.5-20 Hz (tonic-phase tremor)
    // Sensor quality
    float satFrac;       // fraction of samples at/near full scale (clipping)
    // Derived
    Activity activity;
    float score;         // 0-100, how much the window looks like clonic convulsive movement
};

// Input arrays: acceleration in g, angular rate in deg/s, n = kWindow samples.
// If gyroValid is false the g* arrays are ignored (may be nullptr).
WindowFeatures computeFeatures(const float* ax, const float* ay, const float* az,
                               const float* gx, const float* gy, const float* gz,
                               bool gyroValid);

// Full-scale limits used for clipping detection (must match the IMU configuration).
constexpr float kAccFullScale = 8.0f;      // +/- 8 g
constexpr float kGyroFullScale = 2000.0f;  // +/- 2000 deg/s

}  // namespace synapsense
