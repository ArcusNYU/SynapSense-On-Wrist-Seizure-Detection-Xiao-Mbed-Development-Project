// button: used for canceling the pre-alarm in this project
#pragma once

void buttonBegin();

// called when a button press is detected, used to wake up the main loop
void buttonSetWakeHook(void (*hook)());

// check if a button press has been detected since the last call ->
// only count once even if pressed multiple times
bool buttonTakePress();
