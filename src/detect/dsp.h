// Basic signal-processing functions: Hann window, FFT and spectral peak interpolation.
// Standard C++ only, with no hardware libraries, so they can also run on a computer with synthetic data.
#pragma once

#include <stddef.h>

namespace dsp {

// Clamp x to [lo, hi]
inline float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// Symmetric Hann window: w[n] = 0.5 × (1 − cos(2πn / (N − 1))), n = 0 … N − 1.
// Multiplying the signal by it before the FFT tapers both ends smoothly to 0, reducing spectral leakage.
void makeHannWindow(float* out, size_t n);

// In-place n-point complex FFT (radix-2, decimation in time). re and im hold the time-domain signal on
// input and the spectrum on return. n must be a power of 2 no larger than cfg::FFT_SIZE; otherwise it
// returns false and leaves the data unchanged.
bool fft(float* re, float* im, size_t n);

// Parabolic interpolation of a spectral peak: given the largest bin and its two neighbours, returns the
// offset of the true peak from the largest bin, between −0.5 and 0.5 bins. Returns 0 if the three points
// do not form a peak.
float parabolicPeakOffset(float left, float center, float right);

}  // namespace dsp
