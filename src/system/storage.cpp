#include "system/storage.h"

#include <mbed.h>

#include "config.h"

namespace {

// One record at the start of the page. magic, version and size reject a page that was never written or
// holds another layout; the checksum rejects a record whose write was cut short.
struct Record {
  uint32_t     magic;
  uint16_t     version;
  uint16_t     size;      // sizeof(LearnedState)
  uint32_t     checksum;  // FNV-1a over state
  LearnedState state;
};

static_assert(sizeof(Record) % sizeof(uint32_t) == 0, "Flash is programmed in 32-bit words");
static_assert(sizeof(Record) <= cfg::STORAGE_PAGE_SIZE, "the record must fit in one page");

constexpr uint32_t RECORD_MAGIC = 0x53594E53;  // "SYNS"

mbed::FlashIAP flash;
bool           flashReady = false;

bool openFlash() {
  if (!flashReady) {
    flashReady = flash.init() == 0 && flash.get_sector_size(cfg::STORAGE_ADDRESS) == cfg::STORAGE_PAGE_SIZE;
  }
  return flashReady;
}

uint32_t checksum(const LearnedState& state) {
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&state);
  uint32_t       hash  = 2166136261u;
  for (size_t i = 0; i < sizeof(state); ++i) {
    hash = (hash ^ bytes[i]) * 16777619u;
  }
  return hash;
}

}  // namespace

bool storageLoad(LearnedState& state) {
  if (!openFlash()) {
    return false;
  }
  Record record;
  if (flash.read(&record, cfg::STORAGE_ADDRESS, sizeof(record)) != 0) {
    return false;
  }
  if (record.magic != RECORD_MAGIC || record.version != cfg::STORAGE_VERSION ||
      record.size != sizeof(LearnedState) || record.checksum != checksum(record.state)) {
    return false;
  }
  state = record.state;
  return true;
}

bool storageSave(const LearnedState& state) {
  if (!openFlash()) {
    return false;
  }
  Record record;
  record.magic    = RECORD_MAGIC;
  record.version  = cfg::STORAGE_VERSION;
  record.size     = sizeof(LearnedState);
  record.state    = state;
  record.checksum = checksum(record.state);
  return flash.erase(cfg::STORAGE_ADDRESS, cfg::STORAGE_PAGE_SIZE) == 0 &&
         flash.program(&record, cfg::STORAGE_ADDRESS, sizeof(record)) == 0;
}
