// Author: Francis Le Blanc
// telemetry.h

#pragma once
#include <Arduino.h>

// Initializes telemetry to PC interface
void telemetry_init();

// Packs and sends telemetry data to PC interface
void telemetry_update();