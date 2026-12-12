#include "acquire/imu_driver.h"
#include <Arduino.h>
#include <Wire.h>
#include <mbed.h>
#include "acquire/fifo_decode.h"
#include "config.h"
#include "pins.h"

namespace {

constexpr uint8_t  I2C_ADDRESS  = 0x6A;  // SDO/SA0 is tied low on the XIAO; SA0 high would select 0x6B.
constexpr uint32_t I2C_CLOCK_HZ = 400000;

// Register addresses.
constexpr uint8_t REG_FIFO_CTRL1   = 0x06;  // FIFO_CTRL1 through FIFO_CTRL5 are consecutive.
constexpr uint8_t REG_FIFO_CTRL5   = 0x0A;
constexpr uint8_t REG_INT1_CTRL    = 0x0D;
constexpr uint8_t REG_WHO_AM_I     = 0x0F;
constexpr uint8_t REG_CTRL1_XL     = 0x10;
constexpr uint8_t REG_CTRL2_G      = 0x11;
constexpr uint8_t REG_CTRL3_C      = 0x12;
constexpr uint8_t REG_CTRL4_C      = 0x13;
constexpr uint8_t REG_CTRL6_C      = 0x15;
constexpr uint8_t REG_CTRL7_G      = 0x16;
constexpr uint8_t REG_FIFO_STATUS1 = 0x3A;  // FIFO_STATUS1 through FIFO_STATUS4 are consecutive.
constexpr uint8_t REG_FIFO_DATA    = 0x3E;  // Burst reads alternate between 0x3E and 0x3F.

// Register settings.
constexpr uint8_t WHO_AM_I_VALUE        = 0x6A;
constexpr uint8_t CTRL3_SW_RESET        = 0x01;  // Software reset; the sensor clears this bit.
constexpr uint8_t CTRL3_BDU_IF_INC      = 0x44;  // Block data update and address auto-increment.
constexpr uint8_t CTRL1_XL_52HZ_8G      = 0x3E;  // 52 Hz, +/-8 g.
constexpr uint8_t CTRL2_G_52HZ_2000DPS  = 0x3C;  // 52 Hz, +/-2000 dps.
constexpr uint8_t CTRL4_C_DEFAULT       = 0x00;
constexpr uint8_t CTRL6_C_XL_LOW_POWER  = 0x10;  // XL_HM_MODE: accelerometer high-performance mode off.
constexpr uint8_t CTRL7_G_G_LOW_POWER   = 0x80;  // G_HM_MODE: gyroscope high-performance mode off.
constexpr uint8_t FIFO_CTRL3_BOTH       = 0x09;  // Store both sensors without decimation.
constexpr uint8_t FIFO_CTRL4_DEFAULT    = 0x00;
constexpr uint8_t FIFO_CTRL5_BYPASS     = 0x00;  // Bypass mode clears the FIFO.
constexpr uint8_t FIFO_CTRL5_CONTINUOUS = 0x1E;  // 52 Hz, continuous mode; oldest data is overwritten when full.
constexpr uint8_t INT1_FIFO_THRESHOLD   = 0x08;  // Raise INT1 at the FIFO watermark.

constexpr bool LOW_POWER_MODE = false;

constexpr uint16_t WATERMARK_WORDS   = cfg::FIFO_BATCH_SETS * fifo::WORDS_PER_SET;
constexpr uint8_t  SETS_PER_I2C_READ = 20;  // 240 bytes per read, below the Wire receive buffer limit.

constexpr uint32_t POWER_OFF_MS     = 10;
constexpr uint32_t TURN_ON_MS       = 35;
constexpr uint32_t RESET_TIMEOUT_MS = 10;

mbed::InterruptIn fifoInterrupt(IMU_INT1_PIN);
volatile bool     dataReady        = false;
void (*volatile wakeHook)()        = nullptr;
bool              busStarted       = false;
bool              interruptEnabled = false;
bool              discardNextBatch = true;

// Only set flags in the interrupt handler.
void onFifoThreshold() {
  dataReady = true;
  void (*hook)() = wakeHook;
  if (hook != nullptr) {
    hook();
  }
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(I2C_ADDRESS);
  Wire1.write(reg);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t* out, size_t length) {
  Wire1.beginTransmission(I2C_ADDRESS);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) {  // Use a repeated start for the read.
    return false;
  }
  if (Wire1.requestFrom(I2C_ADDRESS, length) != length) {
    return false;
  }
  for (size_t i = 0; i < length; ++i) {
    out[i] = static_cast<uint8_t>(Wire1.read());
  }
  return true;
}
void powerCycle() {
  pinMode(IMU_POWER_PIN, OUTPUT);
  NRF_P1->PIN_CNF[8] = (static_cast<uint32_t>(NRF_GPIO_PIN_DIR_OUTPUT) << GPIO_PIN_CNF_DIR_Pos) |
                       (static_cast<uint32_t>(NRF_GPIO_PIN_INPUT_DISCONNECT) << GPIO_PIN_CNF_INPUT_Pos) |
                       (static_cast<uint32_t>(NRF_GPIO_PIN_NOPULL) << GPIO_PIN_CNF_PULL_Pos) |
                       (static_cast<uint32_t>(NRF_GPIO_PIN_H0H1) << GPIO_PIN_CNF_DRIVE_Pos) |
                       (static_cast<uint32_t>(NRF_GPIO_PIN_NOSENSE) << GPIO_PIN_CNF_SENSE_Pos);
  digitalWrite(IMU_POWER_PIN, LOW);
  delay(POWER_OFF_MS);
  digitalWrite(IMU_POWER_PIN, HIGH);
  delay(TURN_ON_MS);
}

bool softwareReset() {
  if (!writeRegister(REG_CTRL3_C, CTRL3_SW_RESET)) {
    return false;
  }
  const uint32_t start = millis();
  uint8_t        ctrl3 = CTRL3_SW_RESET;
  while (millis() - start < RESET_TIMEOUT_MS) {
    if (readRegisters(REG_CTRL3_C, &ctrl3, 1) && (ctrl3 & CTRL3_SW_RESET) == 0) {
      return true;
    }
  }
  return false;
}

bool restartFifo() { return writeRegister(REG_FIFO_CTRL5, FIFO_CTRL5_BYPASS) && writeRegister(REG_FIFO_CTRL5, FIFO_CTRL5_CONTINUOUS); }

bool configure() {
  const uint8_t fifoSetup[] = {
      static_cast<uint8_t>(WATERMARK_WORDS & 0xFF),  // Low 8 bits of the watermark.
      static_cast<uint8_t>(WATERMARK_WORDS >> 8),    // High 3 bits of the watermark.
      FIFO_CTRL3_BOTH,                               
      FIFO_CTRL4_DEFAULT,                            
  };
  bool ok = writeRegister(REG_CTRL3_C, CTRL3_BDU_IF_INC) && writeRegister(REG_CTRL1_XL, CTRL1_XL_52HZ_8G) &&
            writeRegister(REG_CTRL2_G, CTRL2_G_52HZ_2000DPS) && writeRegister(REG_CTRL4_C, CTRL4_C_DEFAULT) &&
            writeRegister(REG_FIFO_CTRL5, FIFO_CTRL5_BYPASS);
  if (ok && LOW_POWER_MODE) {
    ok = writeRegister(REG_CTRL6_C, CTRL6_C_XL_LOW_POWER) && writeRegister(REG_CTRL7_G, CTRL7_G_G_LOW_POWER);
  }
  for (uint8_t i = 0; ok && i < sizeof(fifoSetup); ++i) {
    ok = writeRegister(REG_FIFO_CTRL1 + i, fifoSetup[i]);
  }
  return ok && writeRegister(REG_INT1_CTRL, INT1_FIFO_THRESHOLD) && writeRegister(REG_FIFO_CTRL5, FIFO_CTRL5_CONTINUOUS);
}

}

bool imuBegin() {
  powerCycle();
  if (!busStarted) {
    Wire1.begin(); 
    Wire1.setClock(I2C_CLOCK_HZ);
    busStarted = true;
  }

  uint8_t whoAmI = 0;
  if (!readRegisters(REG_WHO_AM_I, &whoAmI, 1) || whoAmI != WHO_AM_I_VALUE) {
    return false;
  }
  if (!softwareReset() || !configure()) {
    return false;
  }

  dataReady        = false;
  discardNextBatch = true;
  if (!interruptEnabled) {
    fifoInterrupt.rise(&onFifoThreshold);
    interruptEnabled = true;
  }
  return true;
}

bool imuTakeDataReady() {
  const bool rose = core_util_atomic_exchange_bool(&dataReady, false);
  return rose || fifoInterrupt.read() == 1;
}

bool imuDataWaiting() { return dataReady || fifoInterrupt.read() == 1; }

void imuSetWakeHook(void (*hook)()) { wakeHook = hook; }

ImuBatch imuReadFifo(ImuSample* out, uint16_t maxSamples) {
  ImuBatch batch;

  uint8_t raw[4];
  if (!readRegisters(REG_FIFO_STATUS1, raw, sizeof(raw))) {
    batch.ok = false;  // Nothing was consumed; INT1 is still high, so the next poll retries.
    return batch;
  }
  const fifo::Status status = fifo::parseStatus(raw);

  // A nonzero pattern means the next word is not gx. Restart after misalignment or overflow.
  if (status.overrun || status.pattern != 0) {
    batch.sampleLoss = true;
    batch.ok         = restartFifo();
    return batch;
  }

  uint16_t samplesToRead = status.unreadWords / fifo::WORDS_PER_SET;
  if (samplesToRead > maxSamples) {
    samplesToRead = maxSamples;
  }

  uint8_t rawBytes[SETS_PER_I2C_READ * fifo::BYTES_PER_SET];
  while (batch.count < samplesToRead) {
    const uint16_t remaining = static_cast<uint16_t>(samplesToRead - batch.count);
    const uint8_t samplesThisRead = remaining < SETS_PER_I2C_READ ? static_cast<uint8_t>(remaining) : SETS_PER_I2C_READ;
    if (!readRegisters(REG_FIFO_DATA, rawBytes, static_cast<size_t>(samplesThisRead) * fifo::BYTES_PER_SET)) {
      // A short read may have consumed part of a sample. Do not join data across this gap.
      batch.ok = false;
      batch.sampleLoss = true;
      batch.count = 0;
      batch.clipped = 0;
      restartFifo();
      return batch;
    }
    for (uint8_t i = 0; i < samplesThisRead; ++i) {
      if (fifo::decodeSet(&rawBytes[i * fifo::BYTES_PER_SET], out[batch.count + i])) {
        ++batch.clipped;
      }
    }
    batch.count = static_cast<uint16_t>(batch.count + samplesThisRead);
  }

  if (discardNextBatch && batch.count > 0) {
    discardNextBatch = false;  // Discard the first batch to avoid startup transients.
    batch.count      = 0;
    batch.clipped    = 0;
  }
  return batch;
}
