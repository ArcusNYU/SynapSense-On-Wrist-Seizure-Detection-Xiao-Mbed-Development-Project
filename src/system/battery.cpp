#include "system/battery.h"

#include <Arduino.h>

#include "config.h"
#include "pins.h"

void batteryBegin() {
  // P0.14 low -> enable voltage divider, allowing measurement chip to read
  // P0.14 high -> p-channel MOSFET is turned off, preventing reverse current flow
  pinMode(BATTERY_ENABLE_PIN, OUTPUT);
  digitalWrite(BATTERY_ENABLE_PIN, LOW);
  analogReference(AR_INTERNAL2V4);   // internal 2.4 V reference voltage
  analogAcquisitionTime(AT_40_US);   
  // equivalent resistance of voltage divider is about 338 kΩ, set the longest sampling time
  // which ensures the capacitance of the voltage divider is fully charged
  analogReadResolution(12); // 12-bit resolution
}

// Battery Voltage = ADC_VALUE * ADC_REFERENCE_V / ADC_FULL_SCALE * BATTERY_DIVIDER * BATTERY_CALIBRATION:
float batteryReadVolts() {
  uint32_t sum = 0;
  // sample BATTERY_ADC_PIN=8 times and average the result:
  for (uint8_t i = 0; i < cfg::BATTERY_ADC_SAMPLES; ++i) {
    sum += static_cast<uint32_t>(analogRead(BATTERY_ADC_PIN));
  } 
  const float raw = static_cast<float>(sum) / cfg::BATTERY_ADC_SAMPLES;
  return raw * cfg::ADC_REFERENCE_V / cfg::ADC_FULL_SCALE * cfg::BATTERY_DIVIDER * cfg::BATTERY_CALIBRATION;
}

// Battery Percent = (Voltage - BATTERY_LOW_V) / (BATTERY_FULL_V - BATTERY_LOW_V) * 100.0f:
uint8_t batteryPercent(float volts) {
  const float percent = (volts - cfg::BATTERY_LOW_V) / (cfg::BATTERY_FULL_V - cfg::BATTERY_LOW_V) * 100.0f;
  if (percent <= 0.0f) {
    return 0;
  }
  if (percent >= 100.0f) {
    return 100;
  }
  return static_cast<uint8_t>(percent + 0.5f);
}

bool batteryOnUsbPower() {
  // nRF52840's USB regulator can directly detect if VBUS is present
  return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}
