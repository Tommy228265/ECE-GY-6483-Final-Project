// Small in-place radix-2 FFT (float). Portable: no Arduino / mbed dependencies,
// so the same code runs on the nRF52840 (hardware FPU) and in host unit tests.
#pragma once

#include <stddef.h>

namespace synapsense {

// In-place complex FFT of length n (n must be a power of two).
// re[] and im[] hold the real and imaginary parts.
void fft(float* re, float* im, size_t n);

}  // namespace synapsense
