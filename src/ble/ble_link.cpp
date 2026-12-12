#include "ble/ble_link.h"

#include <ArduinoBLE.h>
#include <string.h>

#include "config.h"

// GATT Architecture:
namespace {

BLEService        service(cfg::BLE_SERVICE_UUID);
BLECharacteristic messageCharacteristic(cfg::BLE_MESSAGE_UUID, BLERead | BLENotify, cfg::MESSAGE_MAX_LEN);
bool              started = false;

}  // namespace
// permission: BLERead | BLENotify

bool bleBegin() {
  if (!BLE.begin()) {
    return false;
  }
  BLE.setLocalName(cfg::BLE_DEVICE_NAME);   // put in scan response
  BLE.setDeviceName(cfg::BLE_DEVICE_NAME);  // put in device name
  BLE.setAdvertisedService(service);        // put service UUID in broadcast packet
  service.addCharacteristic(messageCharacteristic);
  BLE.addService(service);
  // setConnectionInterval() and setSupervisionTimeout() are not used.
  // connection parameters are fully determined by the phone, 
  // tested to be the fastest and lowest notification latency.
  BLE.setAdvertisingInterval(cfg::BLE_ADV_INTERVAL);
  started = BLE.advertise() != 0;
  return started;
}

void blePoll(uint32_t waitMs) {
  if (started) {
    BLE.poll(waitMs);
  }
}

bool bleIsReady() { return started && BLE.connected() && messageCharacteristic.subscribed(); }

bool bleIsConnecting() { return started && BLE.connected() && !messageCharacteristic.subscribed(); }

bool bleSend(const char* text) {
  if (!bleIsReady()) {
    return false;
  }
  // when the send buffer is full, the library will wait for an empty slot before sending, 
  // and multiple consecutive messages will not be lost.
  return messageCharacteristic.writeValue(reinterpret_cast<const uint8_t*>(text), strlen(text)) != 0;
}
