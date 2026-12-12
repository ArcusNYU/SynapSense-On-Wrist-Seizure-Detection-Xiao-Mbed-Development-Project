// Computes the features of one analysis window from its raw data. Standard C++ only, so it can also
// run on a computer with synthetic data.
#pragma once

#include <stddef.h>

#include "types.h"

// All features of a window: first the three intensity features; the FFT for the dominant frequency runs
// only if all three pass the candidate gate.
FeatureVector extractFeatures(const ImuSample* window, size_t count);

// Candidate gate: passes only if all three intensity features reach their thresholds. Passing only means
// the spectrum is worth computing; it never triggers a pre-alert by itself.
bool passesGate(float accRms, float varRate, float gyroRms);

// Removes the mean from each acceleration axis, applies the Hann window, zero-pads to cfg::FFT_SIZE and
// runs the FFT; sums the three power spectra, finds the largest bin between DOM_SEARCH_LO_HZ and
// DOM_SEARCH_HI_HZ, and refines it by parabolic interpolation.
// Returns the dominant frequency in Hz, or 0 if there is too little data or the spectrum is all zero.
float dominantFrequency(const ImuSample* window, size_t count);
