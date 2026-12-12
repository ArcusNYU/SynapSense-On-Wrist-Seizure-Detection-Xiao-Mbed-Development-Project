// Non-volatile storage of what the classifier has learned (S_POS and the templates), in one page of the
// nRF52840's internal Flash (cfg::STORAGE_ADDRESS), so it survives restarts, power loss and firmware updates.
#pragma once

#include "detect/classifier.h"

// Read the saved state at power-on. Returns false and leaves state unchanged if the page holds no valid
// record: first start, another record format (STORAGE_VERSION), or a write cut short by power loss.
bool storageLoad(LearnedState& state);

// Erase the page and write state to it. The page erase halts the CPU for up to 85 ms, so this runs only
// from the main loop, once per review, never during a pre-alert.
bool storageSave(const LearnedState& state);
