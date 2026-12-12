#pragma once
#include <stdint.h>
#include "types.h"

struct ImuBatch {
  uint16_t count      = 0;      // Number of complete six-axis samples returned.
  uint16_t clipped    = 0;      // Samples with at least one axis near full scale.
  bool     ok         = true;   // False if an I2C operation fails.
  bool     sampleLoss = false;  // Data continuity was lost; clear the sample buffer.
};

bool imuBegin();

bool imuTakeDataReady();

bool imuDataWaiting();
// The wake hook runs in interrupt context.
void imuSetWakeHook(void (*hook)());

ImuBatch imuReadFifo(ImuSample* out, uint16_t maxSamples);
