#include "detect/dsp.h"

#include <math.h>

#include "config.h"

namespace dsp {
namespace {

constexpr float PI_F = 3.14159265358979f;

// Twiddle factor table: W^k = exp(−2πi·k / FFT_SIZE), k = 0 … FFT_SIZE/2 − 1.
// Shorter FFTs read the same table with a stride. It is built on the first call to fft().
float twiddleCos[cfg::FFT_SIZE / 2];
float twiddleSin[cfg::FFT_SIZE / 2];
bool  twiddleReady = false;

void buildTwiddles() {
  for (size_t k = 0; k < cfg::FFT_SIZE / 2; ++k) {
    const float angle = -2.0f * PI_F * static_cast<float>(k) / static_cast<float>(cfg::FFT_SIZE);
    twiddleCos[k] = cosf(angle);
    twiddleSin[k] = sinf(angle);
  }
  twiddleReady = true;
}

bool isPowerOfTwo(size_t n) { return n >= 2 && (n & (n - 1)) == 0; }

}  // namespace

void makeHannWindow(float* out, size_t n) {
  if (n == 1) {
    out[0] = 1.0f;
    return;
  }
  for (size_t i = 0; i < n; ++i) {
    out[i] = 0.5f * (1.0f - cosf(2.0f * PI_F * static_cast<float>(i) / static_cast<float>(n - 1)));
  }
}

bool fft(float* re, float* im, size_t n) {
  if (!isPowerOfTwo(n) || n > cfg::FFT_SIZE) {
    return false;
  }
  if (!twiddleReady) {
    buildTwiddles();
  }

  // Step 1: reorder into bit-reversed order, so the stages can then combine in place
  for (size_t i = 1, j = 0; i < n; ++i) {
    size_t bit = n >> 1;
    for (; j & bit; bit >>= 1) {
      j ^= bit;
    }
    j ^= bit;
    if (i < j) {
      float t = re[i];
      re[i]   = re[j];
      re[j]   = t;
      t       = im[i];
      im[i]   = im[j];
      im[j]   = t;
    }
  }

  // Step 2: butterflies; len is the length of the sub-FFTs at this stage
  for (size_t len = 2; len <= n; len <<= 1) {
    const size_t half = len / 2;
    const size_t step = cfg::FFT_SIZE / len;
    for (size_t start = 0; start < n; start += len) {
      for (size_t k = 0; k < half; ++k) {
        const float  wr = twiddleCos[k * step];
        const float  wi = twiddleSin[k * step];
        const size_t a  = start + k;
        const size_t b  = a + half;
        const float  tr = re[b] * wr - im[b] * wi;
        const float  ti = re[b] * wi + im[b] * wr;
        re[b] = re[a] - tr;
        im[b] = im[a] - ti;
        re[a] += tr;
        im[a] += ti;
      }
    }
  }
  return true;
}

float parabolicPeakOffset(float left, float center, float right) {
  const float curvature = left - 2.0f * center + right;
  if (curvature >= 0.0f) {
    return 0.0f;
  }
  return clamp(0.5f * (left - right) / curvature, -0.5f, 0.5f);
}

}  // namespace dsp
