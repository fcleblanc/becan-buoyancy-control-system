// Author: Francis Le Blanc
// control.h

#pragma once
#include <Arduino.h>

// Initializes actuators and default control state
void control_init();

// Updates actuator behavior based on system state and sensor feedback
void control_update();