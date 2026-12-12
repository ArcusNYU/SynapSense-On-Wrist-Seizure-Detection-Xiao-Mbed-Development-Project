#pragma once
#include <stddef.h>
#include <stdint.h>
#include "config.h"
#include "types.h"

class SampleBuffer {
 public:
  void clear();
  void push(const ImuSample* samples, size_t count);
  size_t size() const { return size_; }
  // Copy count samples in chronological order, skipping the newest skipNewest samples.
  // Return false if insufficient data is available.
  bool copyLatest(ImuSample* out, size_t count, size_t skipNewest = 0) const;

 private:
  ImuSample data_[cfg::BUFFER_SAMPLES];
  size_t    next_ = 0;
  size_t    size_ = 0;
};

struct EventSnapshot {
  ImuSample samples[cfg::BUFFER_SAMPLES];
  size_t    count      = 0;
  uint32_t  takenAtMs  = 0;  
  uint16_t  alarmCount = 0;
};
// Capture all buffered samples with the event timestamp and alarm number.
void takeSnapshot(const SampleBuffer& buffer, EventSnapshot& snapshot, uint32_t nowMs, uint16_t alarmCount);
