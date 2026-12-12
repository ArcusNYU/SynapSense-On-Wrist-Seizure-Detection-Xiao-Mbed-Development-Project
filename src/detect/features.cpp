#include "detect/features.h"

#include <math.h>

#include "config.h"
#include "detect/dsp.h"

namespace {

// FFT work buffers, statically allocated, about 3.6 kB
float fftRe[cfg::FFT_SIZE];
float fftIm[cfg::FFT_SIZE];
float power[cfg::FFT_SIZE / 2 + 1];
float hann[cfg::FFT_SIZE];
size_t hannLength = 0;

}  // namespace

bool passesGate(float accRms, float varRate, float gyroRms) {
  return accRms >= cfg::GATE_ACC_RMS_G && varRate >= cfg::GATE_VAR_RATE_GPS && gyroRms >= cfg::GATE_GYRO_RMS_DPS;
}

FeatureVector extractFeatures(const ImuSample* window, size_t count) {
  FeatureVector features{};
  if (window == nullptr || count < 2) {
    return features;
  }

  // First pass: per-axis means. Subtracting them removes gravity and the gyro zero offset, so no
  // calibration at power-on is needed.
  float accMean[3]  = {0.0f, 0.0f, 0.0f};
  float gyroMean[3] = {0.0f, 0.0f, 0.0f};
  for (size_t i = 0; i < count; ++i) {
    for (int axis = 0; axis < 3; ++axis) {
      accMean[axis] += window[i].accel[axis];
      gyroMean[axis] += window[i].gyro[axis];
    }
  }
  for (int axis = 0; axis < 3; ++axis) {
    accMean[axis] /= static_cast<float>(count);
    gyroMean[axis] /= static_cast<float>(count);
  }

  // Second pass: sums of squared deviations and sample-to-sample differences. Two passes avoid the
  // precision loss of "mean of squares minus squared mean" when the mean is large.
  float accSquares  = 0.0f;
  float gyroSquares = 0.0f;
  float stepSum     = 0.0f;
  for (size_t i = 0; i < count; ++i) {
    float stepSquared = 0.0f;
    for (int axis = 0; axis < 3; ++axis) {
      const float a = window[i].accel[axis] - accMean[axis];
      const float g = window[i].gyro[axis] - gyroMean[axis];
      accSquares += a * a;
      gyroSquares += g * g;
      if (i > 0) {
        const float d = static_cast<float>(window[i].accel[axis] - window[i - 1].accel[axis]);
        stepSquared += d * d;
      }
    }
    stepSum += sqrtf(stepSquared);
  }

  // Statistics are computed on the raw integers and converted to g and dps once at the end
  features.accRms  = sqrtf(accSquares / static_cast<float>(count)) * cfg::ACCEL_G_PER_LSB;
  features.gyroRms = sqrtf(gyroSquares / static_cast<float>(count)) * cfg::GYRO_DPS_PER_LSB;
  features.varRate = stepSum / static_cast<float>(count - 1) * cfg::ACCEL_G_PER_LSB * cfg::SAMPLE_RATE_HZ;

  features.gatePassed = passesGate(features.accRms, features.varRate, features.gyroRms);
  features.domFreq    = features.gatePassed ? dominantFrequency(window, count) : 0.0f;
  return features;
}

float dominantFrequency(const ImuSample* window, size_t count) {
  if (window == nullptr || count < 4 || count > cfg::FFT_SIZE) {
    return 0.0f;
  }
  if (hannLength != count) {
    dsp::makeHannWindow(hann, count);
    hannLength = count;
  }

  constexpr size_t BINS = cfg::FFT_SIZE / 2 + 1;
  for (size_t k = 0; k < BINS; ++k) {
    power[k] = 0.0f;
  }

  // Sum the power spectra of the three axes, so the result does not depend on how the band is worn.
  // No FFT of the acceleration magnitude: the magnitude is nonlinear, and a swing perpendicular to
  // gravity would show up at twice its frequency.
  for (int axis = 0; axis < 3; ++axis) {
    float mean = 0.0f;
    for (size_t i = 0; i < count; ++i) {
      mean += window[i].accel[axis];
    }
    mean /= static_cast<float>(count);

    for (size_t i = 0; i < cfg::FFT_SIZE; ++i) {
      fftRe[i] = i < count ? (window[i].accel[axis] - mean) * hann[i] : 0.0f;
      fftIm[i] = 0.0f;
    }
    dsp::fft(fftRe, fftIm, cfg::FFT_SIZE);
    for (size_t k = 0; k < BINS; ++k) {
      power[k] += fftRe[k] * fftRe[k] + fftIm[k] * fftIm[k];
    }
  }

  // Bin k is at k × sample rate / FFT size, about 0.2 Hz per bin
  const float binHz = cfg::SAMPLE_RATE_HZ / static_cast<float>(cfg::FFT_SIZE);
  size_t lo = static_cast<size_t>(ceilf(cfg::DOM_SEARCH_LO_HZ / binHz));
  size_t hi = static_cast<size_t>(floorf(cfg::DOM_SEARCH_HI_HZ / binHz));
  if (lo < 1) {
    lo = 1;
  }
  if (hi > BINS - 2) {
    hi = BINS - 2;
  }

  size_t peak = lo;
  for (size_t k = lo + 1; k <= hi; ++k) {
    if (power[k] > power[peak]) {
      peak = k;
    }
  }
  if (power[peak] <= 0.0f) {
    return 0.0f;
  }
  const float offset = dsp::parabolicPeakOffset(power[peak - 1], power[peak], power[peak + 1]);
  return (static_cast<float>(peak) + offset) * binHz;
}
