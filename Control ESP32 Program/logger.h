// Author: Francis Le Blanc
// logger.h

#pragma once
#include <Arduino.h>
#include "system_data.h"

// Initializes system data logging
bool logger_init();

// Writes system data to SD card
void logger_update(const SystemData &s);