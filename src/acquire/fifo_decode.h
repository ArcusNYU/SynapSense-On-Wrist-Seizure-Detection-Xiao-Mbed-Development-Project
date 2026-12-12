#pragma once
#include <stdint.h>
#include <stdlib.h>
#include "config.h"
#include "types.h"

namespace fifo {

constexpr uint8_t WORDS_PER_SET = 6;   // gx, gy, gz, ax, ay, az; each value is 16 bits.
constexpr uint8_t BYTES_PER_SET = 12;

// FIFO_STATUS1 through FIFO_STATUS4, read in one burst.
struct Status {
  uint16_t unreadWords = 0;  // DIFF_FIFO: 16-bit words waiting in the FIFO.
  uint16_t pattern     = 0;  // Which word is read next; 0 means the next word is gx.
  bool     overrun     = false;
};

inline Status parseStatus(const uint8_t raw[4]) {
  Status status;
  status.unreadWords = static_cast<uint16_t>(((raw[1] & 0x07) << 8) | raw[0]);
  status.pattern     = static_cast<uint16_t>(((raw[3] & 0x03) << 8) | raw[2]);
  status.overrun     = (raw[1] & 0x40) != 0;  // FIFO_STATUS2 OVER_RUN
  return status;
}
// Decode one six-axis sample; return true if any axis is near full scale.
inline bool decodeSet(const uint8_t* bytes, ImuSample& sample) {
  bool clipped = false;
  for (int axis = 0; axis < 3; ++axis) {
    sample.gyro[axis]  = static_cast<int16_t>(static_cast<uint16_t>(bytes[2 * axis] | (bytes[2 * axis + 1] << 8)));
    sample.accel[axis] = static_cast<int16_t>(static_cast<uint16_t>(bytes[6 + 2 * axis] | (bytes[6 + 2 * axis + 1] << 8)));
    clipped = clipped || abs(sample.gyro[axis]) >= cfg::CLIP_RAW_LIMIT || abs(sample.accel[axis]) >= cfg::CLIP_RAW_LIMIT;
  }
  return clipped;
}

}
