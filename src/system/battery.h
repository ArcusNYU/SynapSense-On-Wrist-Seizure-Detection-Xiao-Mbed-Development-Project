// battery voltage: ADC on P0.31 through the on-board divider, enabled by P0.14 held low
#pragma once

#include <stdint.h>

void batteryBegin();

// read battery voltage (V)
float batteryReadVolts();

// linear approximation: 3.5 V -> 0%, 4.2 V -> 100%
uint8_t batteryPercent(float volts);

// whether USB is connected:
bool batteryOnUsbPower();
// then this bool is used to judge:
// when connected, the board is powered by USB and the read voltage is the charger output, not the battery,
// so low battery is not evaluated
// when not connected, the read voltage is the battery voltage

