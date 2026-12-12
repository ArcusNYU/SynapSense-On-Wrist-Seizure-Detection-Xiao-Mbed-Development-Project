
#pragma once

#include <Arduino.h>


// mbed class (using official PinName)
// LEDR & LEDG & LEDB: lit when low voltage
constexpr PinName LED_RED_PIN   = P0_26;  // LEDR
constexpr PinName LED_GREEN_PIN = P0_30;  // LEDG
constexpr PinName LED_BLUE_PIN  = P0_6;   // LEDB
// BUTTON_PIN: button another pin is connected to GND
constexpr PinName BUTTON_PIN    = P1_15;  // D10
// IMU_INT1_PIN: interrupt pin for IMU
constexpr PinName IMU_INT1_PIN  = P0_11;  // PIN_LSM6DS3TR_C_INT1


// Arduino functions (pinMode, digitalWrite, analogRead) use numbers
constexpr pin_size_t IMU_POWER_PIN      = PIN_LSM6DS3TR_C_POWER;  // P1.08: supply power to IMU
// IMU_POWER_PIN: power pin for IMU, used for restarting the IMU
constexpr pin_size_t BATTERY_ADC_PIN    = PIN_VBAT;               // P0.31: 1 MΩ / 510 kΩ voltage divider
// BATTERY_ADC_PIN: battery voltage measurement pin
constexpr pin_size_t BATTERY_ENABLE_PIN = PIN_VBAT_ENABLE;        // P0.14: must always output low voltage
// BATTERY_ENABLE_PIN: enable battery voltage measurement

