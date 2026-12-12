// BLE Link: 
// one service, one "read + notify" characteristic, only sends messages to the phone.
#pragma once

#include <stdint.h>

// start protocol stack, create service, broadcast every 20 ms. 
// automatically resumes broadcast after disconnection. returns false on failure.
bool bleBegin();

// BLE Poll:
// process BLE events, called once per main loop. returns immediately when waitMs = 0;
// otherwise blocks until waitMs elapses or a BLE event occurs, then returns.
void blePoll(uint32_t waitMs = 0);

// phone is connected and subscribed to Message characteristic, only messages sent then are received
bool bleIsReady();

// phone is connected but not subscribed: reading service list or waiting for subscription.
// during this time, phone asks and answers, each request must be responded by blePoll().
bool bleIsConnecting();

// send a message. discarded immediately when phone is not subscribed (no retransmission during disconnection).
// returns false on failure.
bool bleSend(const char* text);
