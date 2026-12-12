#include "acquire/sample_buffer.h"

void SampleBuffer::clear() {
  next_ = 0;
  size_ = 0;
}

void SampleBuffer::push(const ImuSample* samples, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    data_[next_] = samples[i];
    next_        = (next_ + 1) % cfg::BUFFER_SAMPLES;
  }
  size_ = (size_ + count > cfg::BUFFER_SAMPLES) ? cfg::BUFFER_SAMPLES : size_ + count;
}
// Avoid unsigned overflow when checking the available sample count.
bool SampleBuffer::copyLatest(ImuSample* out, size_t count, size_t skipNewest) const {
  if (count > size_ || skipNewest > size_ - count) { 
    return false;
  }
  size_t index = (next_ + cfg::BUFFER_SAMPLES - skipNewest - count) % cfg::BUFFER_SAMPLES;
  for (size_t i = 0; i < count; ++i) {
    out[i] = data_[index];
    index  = (index + 1) % cfg::BUFFER_SAMPLES;
  }
  return true;
}

void takeSnapshot(const SampleBuffer& buffer, EventSnapshot& snapshot, uint32_t nowMs, uint16_t alarmCount) {
  snapshot.count      = buffer.size();
  snapshot.takenAtMs  = nowMs;
  snapshot.alarmCount = alarmCount;
  buffer.copyLatest(snapshot.samples, snapshot.count);
}
